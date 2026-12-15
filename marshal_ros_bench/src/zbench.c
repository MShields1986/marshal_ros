/* Zenoh SHM benchmark with two processes: CDR (same method as rmw_zenoh) and Marshal.
   usage: zbench pub|sub cdr|marshal|marshal_inbuf pose|image|cloud <count> <rate_hz> <port> [noshm]

   Publisher:
   1. Write CLOCK_MONOTONIC into header.stamp, immediately before the encode step.
   2. Encode directly into a Zenoh SHM buffer. This applies to encoded sizes of 512 B or more, which is the
      default threshold of rmw_zenoh.
   3. Publish the buffer.

   Subscriber callback:
   - CDR: deserialize into the ROS C struct.
   - Marshal: put a static handle on the received bytes, then find the pointers to the fields and the payload.
   The program records the latency at two points: when the data is ready, and after it calculates the sum of
   the payload bytes. */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <time.h>
#include <sys/resource.h>
#include <zenoh.h>
#include <marshal_msg_schemas/ros_msgs.h>
#include "cdr.h"
#include "marshal.h"
#include "marshal_inbuffer.h"

#define WARMUP 30
#define SHM_THRESHOLD 512

typedef enum { M_POSE, M_IMAGE, M_CLOUD } Kind;
static Kind kind; static int use_marshal, count, use_shm = 1, is_pub;
static double now_ns(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec * 1e9 + t.tv_nsec; }
static double cpu_us(void) { struct rusage r; getrusage(RUSAGE_SELF, &r); return (r.ru_utime.tv_sec + r.ru_stime.tv_sec) * 1e6 + r.ru_utime.tv_usec + r.ru_stime.tv_usec; }
static uint64_t consume(const uint8_t *p, size_t n) { uint64_t s = 0, w; size_t i; for(i = 0; i + 8 <= n; i += 8) { memcpy(&w, p + i, 8); s += w; } return s; }

static void proc_mem(const char *who)
{
	char line[256]; FILE *f; long hwm = 0, rss = 0, anon = 0, shm = 0, file = 0, pss_anon = 0, pss_shm = 0, pss = 0;
	if((f = fopen("/proc/self/status", "r"))) { while(fgets(line, sizeof line, f)) { sscanf(line, "VmHWM: %ld", &hwm); sscanf(line, "VmRSS: %ld", &rss); sscanf(line, "RssAnon: %ld", &anon); sscanf(line, "RssFile: %ld", &file); sscanf(line, "RssShmem: %ld", &shm); } fclose(f); }
	if((f = fopen("/proc/self/smaps_rollup", "r"))) { while(fgets(line, sizeof line, f)) { sscanf(line, "Pss: %ld", &pss); sscanf(line, "Pss_Anon: %ld", &pss_anon); sscanf(line, "Pss_Shmem: %ld", &pss_shm); } fclose(f); }
	printf("MEM %s peakRSS=%ld KiB RSS=%ld (anon=%ld file=%ld shmem=%ld) PSS=%ld (anon=%ld shmem=%ld)\n", who, hwm, rss, anon, file, shm, pss, pss_anon, pss_shm);
}

/* ---------------- messages ---------------- */
static geometry_msgs_PoseStamped pose; static sensor_msgs_Image img; static sensor_msgs_PointCloud2 cloud;
static sensor_msgs_PointField fields[4];
static const char *schema; static void *c_msg;

static void make_msgs(void)
{
	size_t i;
	geometry_msgs_PoseStamped p = {{{0, 0}, {"map", 3, 4}}, {{1.5, -2.25, 3.0}, {0.0, 0.0, 0.7071068, 0.7071068}}};
	sensor_msgs_PointField f[4] = {{{"x", 1, 2}, 0, 7, 1}, {{"y", 1, 2}, 4, 7, 1}, {{"z", 1, 2}, 8, 7, 1}, {{"intensity", 9, 10}, 12, 7, 1}};
	pose = p; memcpy(fields, f, sizeof f);
	img.header.frame_id.data = "camera_optical"; img.header.frame_id.size = 14; img.header.frame_id.capacity = 15;
	img.height = 1080; img.width = 1920; img.encoding.data = "rgb8"; img.encoding.size = 4; img.encoding.capacity = 5; img.step = 1920 * 3;
	img.data.size = img.data.capacity = 1920 * 1080 * 3; img.data.data = is_pub ? malloc(img.data.size) : NULL;
	for(i = 0; is_pub && i < img.data.size; i++) img.data.data[i] = (uint8_t)(i * 31 + 7);
	cloud.header.frame_id.data = "lidar"; cloud.header.frame_id.size = 5; cloud.header.frame_id.capacity = 6;
	cloud.height = 1; cloud.width = 262144; cloud.fields.data = fields; cloud.fields.size = cloud.fields.capacity = 4;
	cloud.point_step = 16; cloud.row_step = 16 * 262144; cloud.is_dense = true;
	cloud.data.size = cloud.data.capacity = 262144 * 16; cloud.data.data = is_pub ? malloc(cloud.data.size) : NULL;
	for(i = 0; is_pub && i < cloud.data.size / 4; i++) ((float *)cloud.data.data)[i] = (float)i * 0.25f;
	if(kind == M_POSE) { schema = schema_pose_stamped; c_msg = &pose; }
	else if(kind == M_IMAGE) { schema = schema_image; c_msg = &img; }
	else { schema = schema_pointcloud2; c_msg = &cloud; }
}
static std_msgs_Header *msg_header(void) { return kind == M_POSE ? &pose.header : kind == M_IMAGE ? &img.header : &cloud.header; }
static void set_seq(uint64_t seq) { if(kind == M_POSE) pose.pose.position.x = (double)seq; else memcpy(kind == M_IMAGE ? img.data.data : cloud.data.data, &seq, 8); }

/* ---------------- encoders ---------------- */
static size_t cdr_size(void) { return kind == M_POSE ? cdr_size_pose(&pose) : kind == M_IMAGE ? cdr_size_image(&img) : cdr_size_cloud(&cloud); }
static size_t cdr_write(uint8_t *b) { return kind == M_POSE ? cdr_write_pose(b, &pose) : kind == M_IMAGE ? cdr_write_image(b, &img) : cdr_write_cloud(b, &cloud); }

static MarshalHandleHeader *m_layout, *m_schema; static void *m_cache;
static MarshalHandleHeader *marshal_build(void)
{
	MarshalHandleHeader *d = marshal_parser_from_c_code((char *)schema, kind == M_IMAGE ? img.data.size + 4096 : kind == M_CLOUD ? cloud.data.size + 4096 : 1024, FALSE);
	if(!marshal_transform(m_cache, m_layout, d, c_msg, NULL)) { fprintf(stderr, "marshal transform failed\n"); exit(1); }
	return d;
}

/* ---------------- zenoh ---------------- */
static z_owned_session_t session;
static void open_session(int listen, int port)
{
	z_owned_config_t cfg; char ep[64];
	z_config_default(&cfg);
	snprintf(ep, sizeof ep, "[\"tcp/127.0.0.1:%d\"]", port);
	zc_config_insert_json5(z_loan_mut(cfg), "mode", "\"peer\"");
	zc_config_insert_json5(z_loan_mut(cfg), listen ? "listen/endpoints" : "connect/endpoints", ep);
	zc_config_insert_json5(z_loan_mut(cfg), "scouting/multicast/enabled", "false");
	zc_config_insert_json5(z_loan_mut(cfg), "transport/shared_memory/enabled", use_shm ? "true" : "false");
	if(use_shm)
	{
		zc_config_insert_json5(z_loan_mut(cfg), "transport/shared_memory/mode", "\"init\"");
		zc_config_insert_json5(z_loan_mut(cfg), "transport/shared_memory/transport_optimization/enabled", "true");
		zc_config_insert_json5(z_loan_mut(cfg), "transport/shared_memory/transport_optimization/pool_size", "67108864");
	}
	if(z_open(&session, z_move(cfg), NULL) != Z_OK) { fprintf(stderr, "z_open failed\n"); exit(1); }
}

static size_t payload_align_min = (size_t)1 << 62;
/* ---------------- publisher ---------------- */
static const z_loaned_shm_provider_t *g_lp; static long alloc_fail_g = 0;
/* Get a standard block, with no alignment, from the provider of the session. The in-buffer code aligns the
   absolute address. Each process maps the SHM segment at a page boundary. Thus a payload that has a 64-byte
   alignment here has the same alignment for the subscribers. */
static uint8_t *alloc_dst(size_t *size, z_buf_layout_alloc_result_t *r, uint8_t **heap)
{
	*heap = NULL;
	if(use_shm && *size >= SHM_THRESHOLD)
	{
		z_shm_provider_alloc_gc_defrag(r, g_lp, *size);
		if(r->status == ZC_BUF_LAYOUT_ALLOC_STATUS_OK) return z_shm_mut_data_mut(z_loan_mut(r->buf));
		if(alloc_fail_g++ == 0) fprintf(stderr, "shm alloc failed: status %d (size %zu)\n", (int)r->status, *size);
	}
	return *heap = malloc(*size);
}
static int run_pub(double rate)
{
	z_owned_publisher_t pub; z_view_keyexpr_t ke; z_owned_shared_shm_provider_t prov; enum z_shm_provider_state st;
	const z_loaned_shm_provider_t *lp = NULL;
	double period = 1e9 / rate, next, t_enc = 0, cpu0 = 0, t0;
	long shm_sent = 0, net_sent = 0, alloc_fail = 0, inbuf_ok = 0, inbuf_fallback = 0; size_t est_size = 0;
	int i;
	z_view_keyexpr_from_str(&ke, "bench/msg");
	z_declare_publisher(z_loan(session), &pub, z_loan(ke), NULL);
	if(use_shm)
	{
		if(z_obtain_shm_provider(z_loan(session), true, &prov, &st) != Z_OK) { fprintf(stderr, "no shm provider (state %d)\n", (int)st); return 1; }
		lp = g_lp = z_shared_shm_provider_loan_as(z_loan(prov));
	}
	if(use_marshal) { m_layout = marshal_parser_from_c_code((char *)schema, 0, TRUE); m_schema = marshal_parser_from_c_code((char *)schema, 0, FALSE); m_cache = marshal_transform_create(m_layout, m_schema, TRUE, FALSE); }
	{ z_matching_status_t ms = {0}; double tw = now_ns(); /* wait for the subscriber */
	  while(!(z_publisher_get_matching_status(z_loan(pub), &ms) == Z_OK && ms.matching)) { struct timespec ts = {0, 10000000}; nanosleep(&ts, NULL); if(now_ns() - tw > 10e9) { fprintf(stderr, "no subscriber\n"); return 1; } } }
	{ struct timespec ts = {0, 200000000}; nanosleep(&ts, NULL); }
	next = now_ns();
	for(i = 0; i < count + WARMUP; i++)
	{
		z_owned_bytes_t payload; double ts; size_t size; uint8_t *dst = NULL, *heap = NULL;
		z_buf_layout_alloc_result_t r; MarshalHandleHeader *mh = NULL;
		{ struct timespec dl = {(time_t)(next / 1e9), (long)((uint64_t)next % 1000000000ull)}; clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &dl, NULL); }
		next += period;
		if(i == WARMUP) cpu0 = cpu_us();
		set_seq((uint64_t)i);
		ts = now_ns();
		msg_header()->stamp.sec = (int32_t)(ts / 1e9); msg_header()->stamp.nanosec = (uint32_t)((uint64_t)ts % 1000000000ull);
		t0 = now_ns();
		/* encode */
		if(use_marshal == 2)
		{
			/* In-buffer: build the message directly in the SHM block. The last message gives the block size. If the
			   message does not fit, build it one more time in a block of marshal_handle_in_buffer_retry_size bytes. */
			MarshalHandleHeader stack, *h; size_t used, content;
			if(est_size == 0) est_size = marshal_handle_in_buffer_min_size(m_schema) + MARSHAL_INBUFFER_MIN_PAD;
			size = est_size;
			for(;;)
			{
				dst = alloc_dst(&size, &r, &heap);
				h = marshal_handle_create_in_buffer(&stack, m_schema, dst, size);
				if(!h || !marshal_transform(m_cache, m_layout, h, c_msg, NULL)) { fprintf(stderr, "in-buffer transform failed\n"); exit(1); }
				content = marshal_handle_in_buffer_next_size(h);
				used = marshal_handle_in_buffer_finish(h);
				if(used != 0) { est_size = content; marshal_handle_free(h); break; }
				size = marshal_handle_in_buffer_retry_size(h);
				marshal_handle_free(h);
				if(heap) free(heap); else z_drop(z_move(r.buf));
				inbuf_fallback++;
			}
			inbuf_ok++;
		} else
		{
			if(use_marshal) { mh = marshal_build(); size = marshal_handle_write_buffer_size(mh); est_size = size; }
			else size = cdr_size();
			dst = alloc_dst(&size, &r, &heap);
			if(use_marshal) { marshal_handle_write_buffer(mh, dst); marshal_handle_free(mh); }
			else cdr_write(dst);
		}
		if(heap) { z_bytes_copy_from_buf(&payload, heap, size); free(heap); net_sent++; }
		else { z_bytes_from_shm_mut(&payload, z_move(r.buf)); shm_sent++; }
		if(i >= WARMUP) t_enc += now_ns() - t0;
		z_publisher_put(z_loan(pub), z_move(payload), NULL);
	}
	{ struct timespec ts = {1, 0}; nanosleep(&ts, NULL); }
	alloc_fail = alloc_fail_g;
	printf("PUB codec=%s msg=%s size_shm_msgs=%ld net_msgs=%ld alloc_fail=%ld inbuf_ok=%ld inbuf_fallback=%ld encode_us=%.1f cpu_us_per_msg=%.1f\n",
		use_marshal == 2 ? "marshal_inbuf" : use_marshal ? "marshal" : "cdr", kind == M_POSE ? "pose" : kind == M_IMAGE ? "image" : "cloud", shm_sent, net_sent, alloc_fail, inbuf_ok, inbuf_fallback, t_enc / count / 1e3, (cpu_us() - cpu0) / count);
	proc_mem("pub");
	z_drop(z_move(pub));
	if(use_shm) z_drop(z_move(prov));
	return 0;
}

/* ---------------- subscriber ---------------- */
static double *lat_ready, *lat_consumed, *decode_us; static int received = 0, got_last = 0, shm_recv = 0, bad = 0; static double sub_cpu0 = 0;
static volatile uint64_t sink;

static void on_sample(z_loaned_sample_t *sample, void *ctx)
{
	const z_loaned_bytes_t *p = z_sample_payload(sample);
	const z_loaned_shm_t *shm; z_view_slice_t view; z_owned_slice_t owned; int owned_used = 0;
	const uint8_t *data; size_t len, psize = 0; const uint8_t *payload = NULL;
	double t0 = now_ns(), t_ready, stamp; uint64_t seq = 0; int32_t sec = 0; uint32_t nsec = 0;
	(void)ctx;
	if(z_bytes_as_loaned_shm(p, &shm) == Z_OK) { data = z_shm_data(shm); len = z_shm_len(shm); shm_recv++; }
	else if(z_bytes_get_contiguous_view(p, &view) == Z_OK) { data = z_slice_data(z_view_slice_loan(&view)); len = z_slice_len(z_view_slice_loan(&view)); }
	else { z_bytes_to_slice(p, &owned); data = z_slice_data(z_loan(owned)); len = z_slice_len(z_loan(owned)); owned_used = 1; }
	if(!use_marshal)
	{
		/* same method as rmw_zenoh: deserialize into the ROS C struct (allocates memory and copies the data) */
		int ok;
		if(kind == M_POSE) { geometry_msgs_PoseStamped m = {0}; ok = cdr_read_pose(data, len, &m); sec = m.header.stamp.sec; nsec = m.header.stamp.nanosec; seq = (uint64_t)m.pose.position.x; t_ready = now_ns(); ros_free_header(&m.header); }
		else if(kind == M_IMAGE) { sensor_msgs_Image m = {0}; ok = cdr_read_image(data, len, &m); sec = m.header.stamp.sec; nsec = m.header.stamp.nanosec; memcpy(&seq, m.data.data, 8); t_ready = now_ns(); sink += consume(m.data.data, m.data.size); ros_free_image(&m); }
		else { sensor_msgs_PointCloud2 m = {0}; ok = cdr_read_cloud(data, len, &m); sec = m.header.stamp.sec; nsec = m.header.stamp.nanosec; memcpy(&seq, m.data.data, 8); t_ready = now_ns(); sink += consume(m.data.data, m.data.size); ros_free_cloud(&m); }
		if(!ok) bad++;
	} else
	{
		/* Marshal: put a static handle on the received bytes and read the data in position */
		MarshalHandleHeader stack, *s = marshal_handle_create_static(&stack, (uint8 *)data, len, MARSHAL_VL_VERIFY_SILENT);
		if(!s) { bad++; goto done; }
		{
			MarshalAccessReturnCode rc; MarshalAllocationID hdr = marshal_pointer_root_get(s, "header", &rc), st = marshal_pointer_get(s, hdr, "stamp", &rc);
			sec = marshal_int32_get(s, st, "sec", 0, NULL); nsec = marshal_uint32_get(s, st, "nanosec", 0, NULL);
			if(kind == M_POSE) { MarshalAllocationID pose_id = marshal_pointer_root_get(s, "pose", &rc); seq = (uint64_t)marshal_real64_get(s, marshal_pointer_get(s, pose_id, "position", &rc), "x", 0, NULL); }
			else { MarshalTypeID type; uint32 dims[MARSHAL_LIMIT_ALLOCATION_DIMENSIONS_FOLD_MAX]; uint folds;
				payload = marshal_allocation_get(s, marshal_pointer_root_get(s, "data", &rc), &psize, &type, dims, &folds);
				if(payload) { size_t a = (size_t)payload; payload_align_min = payload_align_min < (a & -a) ? payload_align_min : (a & -a); }
				if(payload) memcpy(&seq, payload, 8); else bad++; }
		}
		t_ready = now_ns();
		if(payload) sink += consume(payload, psize);
	}
	stamp = sec * 1e9 + nsec;
	if(seq >= WARMUP && received < count)
	{
		if(received == 0) sub_cpu0 = cpu_us();
		lat_ready[received] = (t_ready - stamp) / 1e3; lat_consumed[received] = (now_ns() - stamp) / 1e3; decode_us[received] = (t_ready - t0) / 1e3;
		received++;
	}
	if(seq == (uint64_t)(count + WARMUP - 1)) got_last = 1;
done:
	if(owned_used) z_drop(z_move(owned));
}

static int cmpd(const void *a, const void *b) { double x = *(const double *)a, y = *(const double *)b; return x < y ? -1 : x > y; }
static void pct(const char *name, double *v, int n)
{ qsort(v, n, sizeof *v, cmpd); printf(" %s_us p50=%.1f p90=%.1f p99=%.1f max=%.1f", name, v[n / 2], v[(int)(n * 0.9)], v[(int)(n * 0.99)], v[n - 1]); }

static int run_sub(void)
{
	z_owned_subscriber_t sub; z_view_keyexpr_t ke; z_owned_closure_sample_t cb; double t0 = now_ns(), cpu_total;
	lat_ready = calloc(count, sizeof(double)); lat_consumed = calloc(count, sizeof(double)); decode_us = calloc(count, sizeof(double));
	z_view_keyexpr_from_str(&ke, "bench/msg");
	z_closure(&cb, on_sample, NULL, NULL);
	z_declare_subscriber(z_loan(session), &sub, z_loan(ke), z_move(cb), NULL);
	while(!got_last && now_ns() - t0 < 120e9) { struct timespec ts = {0, 5000000}; nanosleep(&ts, NULL); }
	cpu_total = cpu_us() - sub_cpu0;
	if(use_marshal && kind != M_POSE) printf("SUB payload_min_alignment=%zu\n", payload_align_min > 4096 ? (size_t)4096 : payload_align_min);
	printf("SUB codec=%s msg=%s received=%d shm=%d bad=%d cpu_us_per_msg=%.1f", use_marshal == 2 ? "marshal_inbuf" : use_marshal ? "marshal" : "cdr", kind == M_POSE ? "pose" : kind == M_IMAGE ? "image" : "cloud", received, shm_recv, bad, received ? cpu_total / received : 0);
	if(received) { pct("decode", decode_us, received); pct("lat_ready", lat_ready, received); pct("lat_consumed", lat_consumed, received); }
	printf("\n");
	proc_mem("sub");
	z_drop(z_move(sub));
	return received == count ? 0 : 1;
}

int main(int argc, char **argv)
{
	int rc;
	if(argc < 7) { fprintf(stderr, "usage: zbench pub|sub cdr|marshal|marshal_inbuf pose|image|cloud count rate port [noshm]\n"); return 2; }
	setvbuf(stdout, NULL, _IOLBF, 0);
	is_pub = !strcmp(argv[1], "pub"); use_marshal = !strcmp(argv[2], "marshal_inbuf") ? 2 : !strcmp(argv[2], "marshal");
	kind = !strcmp(argv[3], "pose") ? M_POSE : !strcmp(argv[3], "image") ? M_IMAGE : M_CLOUD;
	count = atoi(argv[4]);
	if(argc > 7 && !strcmp(argv[7], "noshm")) use_shm = 0;
	make_msgs();
	open_session(is_pub, atoi(argv[6]));
	rc = is_pub ? run_pub(atof(argv[5])) : run_sub();
	z_drop(z_move(session));
	return rc;
}
