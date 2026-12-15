/* End-to-end Zenoh SHM benchmark with real ROS 2 message types: CDR (same method as rmw_zenoh) and Marshal.
   usage: e2e_bench pub|sub cdr|marshal_copy|marshal_inplace|marshal_direct <type> <size> <count> <rate_hz> <port>

   Publisher:
   - The publisher fills the catalog message one time.
   - It encodes each sample directly into a Zenoh SHM block. This applies to messages of 512 B or more, which is
     the default threshold of rmw_zenoh. It copies smaller messages into a standard Zenoh buffer, the same as rmw_zenoh.
   - It publishes each sample with an attachment {seq, send time}. The send time is immediately before the encode step.
       cdr:      size = 4 + get_serialized_size, then Fast-CDR serializes into the block
       marshal*: in-buffer build. The last message gives the block size. The publisher tries again one time if
                 the block is too small.

   Subscriber callback:
   - The callback reads each field of the message to calculate a checksum. It compares this checksum with the
     checksum of a local reference message.
       cdr:             deserialize into the same C message each time + checksum
       marshal_copy:    static handle (verified) + transform into a C message + checksum + fini
       marshal_inplace: static handle (verified) + checksum from fields in the buffer, with the Marshal access API
       marshal_direct:  static handle (verified) + checksum from fields in the buffer, at offsets calculated one
                        time for each type. Generated access functions can use this method.

   Latency = end of callback - send time (same computer, CLOCK_MONOTONIC). */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <time.h>
#include <sys/resource.h>
#include <zenoh.h>
#include "marshal.h"
#include "marshal_inbuffer.h"
#include "rosmarshal.h"
#include "cdr_glue.h"
#include "catalog.h"

#define WARMUP 20
#define SHM_THRESHOLD 512

enum { C_CDR, C_MARSHAL_COPY, C_MARSHAL_INPLACE, C_MARSHAL_DIRECT, C_COUNT };
static const char *codec_names[] = {"cdr", "marshal_copy", "marshal_inplace", "marshal_direct"};
static int codec, count, is_pub;
static const CatalogEntry *entry; static size_t msg_n;
static const rosidl_message_type_support_t *its, *fts;
static MarshalHandleHeader *m_layout, *m_schema; static void *m_to_m, *m_to_c;
static uint64_t expected_checksum;

static double now_ns(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec * 1e9 + t.tv_nsec; }
static double cpu_us(void) { struct rusage r; getrusage(RUSAGE_SELF, &r); return (r.ru_utime.tv_sec + r.ru_stime.tv_sec) * 1e6 + r.ru_utime.tv_usec + r.ru_stime.tv_usec; }
static int cmpd(const void *a, const void *b) { double x = *(const double *)a, y = *(const double *)b; return x < y ? -1 : x > y; }
static long peak_rss_kib(void) { struct rusage r; getrusage(RUSAGE_SELF, &r); return r.ru_maxrss; }

static z_owned_session_t session;
static void open_session(int listen, int port)
{
	z_owned_config_t cfg; char ep[64];
	z_config_default(&cfg);
	snprintf(ep, sizeof ep, "[\"tcp/127.0.0.1:%d\"]", port);
	zc_config_insert_json5(z_loan_mut(cfg), "mode", "\"peer\"");
	zc_config_insert_json5(z_loan_mut(cfg), listen ? "listen/endpoints" : "connect/endpoints", ep);
	zc_config_insert_json5(z_loan_mut(cfg), "scouting/multicast/enabled", "false");
	zc_config_insert_json5(z_loan_mut(cfg), "transport/shared_memory/enabled", "true");
	zc_config_insert_json5(z_loan_mut(cfg), "transport/shared_memory/mode", "\"init\"");
	zc_config_insert_json5(z_loan_mut(cfg), "transport/shared_memory/transport_optimization/enabled", "true");
	zc_config_insert_json5(z_loan_mut(cfg), "transport/shared_memory/transport_optimization/pool_size", "268435456");
	if(z_open(&session, z_move(cfg), NULL) != Z_OK) { fprintf(stderr, "z_open failed\n"); exit(1); }
}

/* ---------------- publisher ---------------- */
static const z_loaned_shm_provider_t *g_lp; static long alloc_fail = 0;
static uint8_t *alloc_dst(size_t size, z_buf_layout_alloc_result_t *r, uint8_t **heap)
{
	*heap = NULL;
	if(size >= SHM_THRESHOLD)
	{
		z_shm_provider_alloc_gc_defrag(r, g_lp, size);
		if(r->status == ZC_BUF_LAYOUT_ALLOC_STATUS_OK) return z_shm_mut_data_mut(z_loan_mut(r->buf));
		if(alloc_fail++ == 0) fprintf(stderr, "shm alloc failed: status %d (size %zu)\n", (int)r->status, size);
	}
	return *heap = malloc(size);
}
static void release_dst(z_buf_layout_alloc_result_t *r, uint8_t *heap) { if(heap) free(heap); else z_drop(z_move(r->buf)); }

static int run_pub(double rate)
{
	z_owned_publisher_t pub; z_view_keyexpr_t ke; z_owned_shared_shm_provider_t prov; enum z_shm_provider_state st;
	double period = 1e9 / rate, next, t_enc = 0, cpu0 = 0;
	long shm_sent = 0, net_sent = 0, retries = 0; size_t est_size = 0, wire = 0; int i;
	void *msg = rosmarshal_msg_create(its);
	entry->fill(msg, msg_n);
	z_view_keyexpr_from_str(&ke, "bench/e2e");
	z_declare_publisher(z_loan(session), &pub, z_loan(ke), NULL);
	if(z_obtain_shm_provider(z_loan(session), true, &prov, &st) != Z_OK) { fprintf(stderr, "no shm provider (state %d)\n", (int)st); return 1; }
	g_lp = z_shared_shm_provider_loan_as(z_loan(prov));
	{ z_matching_status_t ms = {0}; double tw = now_ns();
	  while(!(z_publisher_get_matching_status(z_loan(pub), &ms) == Z_OK && ms.matching)) { struct timespec ts = {0, 10000000}; nanosleep(&ts, NULL); if(now_ns() - tw > 10e9) { fprintf(stderr, "no subscriber\n"); return 1; } } }
	{ struct timespec ts = {0, 200000000}; nanosleep(&ts, NULL); }
	next = now_ns();
	for(i = 0; i < count + WARMUP; i++)
	{
		z_owned_bytes_t payload, att; z_publisher_put_options_t opts; z_buf_layout_alloc_result_t r;
		uint8_t *dst, *heap; size_t size; double t0; uint64_t a[2];
		{ struct timespec dl = {(time_t)(next / 1e9), (long)((uint64_t)next % 1000000000ull)}; clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &dl, NULL); }
		next += period;
		if(i == WARMUP) cpu0 = cpu_us();
		t0 = now_ns();
		if(codec == C_CDR)
		{
			size = cdr_estimated_size(fts, msg);
			dst = alloc_dst(size, &r, &heap);
			size = cdr_serialize(fts, msg, dst, size);
			if(!size) { fprintf(stderr, "cdr serialize failed\n"); exit(1); }
		} else
		{
			MarshalHandleHeader stack, *h; size_t used, content;
			if(est_size == 0) est_size = marshal_handle_in_buffer_min_size(m_schema) + MARSHAL_INBUFFER_MIN_PAD;
			size = est_size;
			for(;;)
			{
				dst = alloc_dst(size, &r, &heap);
				h = marshal_handle_create_in_buffer(&stack, m_schema, dst, size);
				if(!h || !marshal_transform(m_to_m, m_layout, h, msg, NULL)) { fprintf(stderr, "in-buffer transform failed\n"); exit(1); }
				content = marshal_handle_in_buffer_next_size(h);
				used = marshal_handle_in_buffer_finish(h);
				if(used != 0) { est_size = content; size = used; marshal_handle_free(h); break; }
				size = marshal_handle_in_buffer_retry_size(h);
				marshal_handle_free(h);
				release_dst(&r, heap);
				retries++;
			}
		}
		/* small messages: copy into a standard buffer (the benchmark does not use SHM blocks below the threshold) */
		if(heap) { z_bytes_copy_from_buf(&payload, heap, size); free(heap); net_sent++; }
		else { z_bytes_from_shm_mut(&payload, z_move(r.buf)); shm_sent++; }
		if(i >= WARMUP) t_enc += now_ns() - t0;
		wire = size;
		a[0] = (uint64_t)i; a[1] = (uint64_t)t0;
		z_bytes_copy_from_buf(&att, (const uint8_t *)a, sizeof a);
		z_publisher_put_options_default(&opts);
		opts.attachment = z_move(att);
		z_publisher_put(z_loan(pub), z_move(payload), &opts);
	}
	{ struct timespec ts = {1, 0}; nanosleep(&ts, NULL); }
	printf("PUB codec=%s type=%s n=%zu wire_bytes=%zu shm_msgs=%ld net_msgs=%ld alloc_fail=%ld retries=%ld encode_us=%.2f cpu_us_per_msg=%.2f peak_rss_kib=%ld\n",
		codec_names[codec], entry->name, msg_n, wire, shm_sent, net_sent, alloc_fail, retries, t_enc / count / 1e3, (cpu_us() - cpu0) / count, peak_rss_kib());
	z_drop(z_move(pub));
	z_drop(z_move(prov));
	rosmarshal_msg_destroy(its, msg);
	return 0;
}

/* ---------------- subscriber ---------------- */
static double *lat_us, *cb_us; static int received = 0, got_last = 0, shm_recv = 0, bad = 0; static double sub_cpu0 = 0;
static void *sub_msg;

static void on_sample(z_loaned_sample_t *sample, void *ctx)
{
	const z_loaned_bytes_t *p = z_sample_payload(sample), *att = z_sample_attachment(sample);
	const z_loaned_shm_t *shm; z_view_slice_t view; z_owned_slice_t owned; int owned_used = 0;
	const uint8_t *data; size_t len; double t0 = now_ns(), t1; uint64_t a[2] = {0, 0}, cs = 0;
	(void)ctx;
	if(att) { z_owned_slice_t s; z_bytes_to_slice(att, &s); if(z_slice_len(z_loan(s)) == sizeof a) memcpy(a, z_slice_data(z_loan(s)), sizeof a); z_drop(z_move(s)); }
	if(z_bytes_as_loaned_shm(p, &shm) == Z_OK) { data = z_shm_data(shm); len = z_shm_len(shm); shm_recv++; }
	else if(z_bytes_get_contiguous_view(p, &view) == Z_OK) { data = z_slice_data(z_view_slice_loan(&view)); len = z_slice_len(z_view_slice_loan(&view)); }
	else { z_bytes_to_slice(p, &owned); data = z_slice_data(z_loan(owned)); len = z_slice_len(z_loan(owned)); owned_used = 1; }
	if(codec == C_CDR)
	{
		if(cdr_deserialize(fts, data, len, sub_msg)) cs = rosmarshal_checksum_c(its, sub_msg);
	} else
	{
		MarshalHandleHeader stack, *h = marshal_handle_create_static(&stack, (uint8 *)data, len, MARSHAL_VL_VERIFY_SILENT);
		if(h && codec == C_MARSHAL_INPLACE) cs = rosmarshal_checksum_marshal(its, h);
		else if(h && codec == C_MARSHAL_DIRECT) cs = rosmarshal_checksum_marshal_direct(its, h);
		else if(h && marshal_transform(m_to_c, h, m_layout, NULL, sub_msg)) { cs = rosmarshal_checksum_c(its, sub_msg); rosmarshal_msg_fini_keep(its, sub_msg); }
	}
	t1 = now_ns();
	if(cs != expected_checksum) bad++;
	if(a[0] >= WARMUP && received < count)
	{
		if(received == 0) sub_cpu0 = cpu_us();
		lat_us[received] = (t1 - (double)a[1]) / 1e3; cb_us[received] = (t1 - t0) / 1e3;
		received++;
	}
	if(a[0] == (uint64_t)(count + WARMUP - 1)) got_last = 1;
	if(owned_used) z_drop(z_move(owned));
}
static void pct(const char *name, double *v, int n)
{ qsort(v, n, sizeof *v, cmpd); printf(" %s_p50=%.2f %s_p90=%.2f %s_p99=%.2f %s_max=%.2f", name, v[n / 2], name, v[(int)(n * 0.9)], name, v[(int)(n * 0.99)], name, v[n - 1]); }

static int run_sub(void)
{
	z_owned_subscriber_t sub; z_view_keyexpr_t ke; z_owned_closure_sample_t cb; double t0 = now_ns(), cpu_total; void *ref;
	lat_us = calloc(count, sizeof(double)); cb_us = calloc(count, sizeof(double));
	ref = rosmarshal_msg_create(its); entry->fill(ref, msg_n); expected_checksum = rosmarshal_checksum_c(its, ref); rosmarshal_msg_destroy(its, ref);
	sub_msg = codec == C_CDR ? rosmarshal_msg_create(its) : calloc(1, rosmarshal_msg_size(its));
	z_view_keyexpr_from_str(&ke, "bench/e2e");
	z_closure(&cb, on_sample, NULL, NULL);
	z_declare_subscriber(z_loan(session), &sub, z_loan(ke), z_move(cb), NULL);
	while(!got_last && now_ns() - t0 < 180e9) { struct timespec ts = {0, 5000000}; nanosleep(&ts, NULL); }
	cpu_total = cpu_us() - sub_cpu0;
	printf("SUB codec=%s type=%s n=%zu received=%d shm=%d bad=%d cpu_us_per_msg=%.2f", codec_names[codec], entry->name, msg_n, received, shm_recv, bad, received ? cpu_total / received : 0);
	if(received) { pct("cb_us", cb_us, received); pct("lat_us", lat_us, received); }
	printf(" peak_rss_kib=%ld\n", peak_rss_kib());
	z_drop(z_move(sub));
	return received == count && bad == 0 ? 0 : 1;
}

int main(int argc, char **argv)
{
	int rc;
	if(argc < 8) { fprintf(stderr, "usage: e2e_bench pub|sub cdr|marshal_copy|marshal_inplace|marshal_direct <type> <size> <count> <rate_hz> <port>\n"); return 2; }
	setvbuf(stdout, NULL, _IOLBF, 0);
	is_pub = !strcmp(argv[1], "pub");
	for(codec = 0; codec < C_COUNT && strcmp(argv[2], codec_names[codec]); codec++);
	if(codec == C_COUNT) { fprintf(stderr, "unknown codec %s\n", argv[2]); return 2; }
	if(!(entry = catalog_find(argv[3]))) { fprintf(stderr, "unknown type %s\n", argv[3]); return 2; }
	msg_n = (size_t)atoll(argv[4]); count = atoi(argv[5]);
	its = entry->introspection(); fts = entry->fastrtps();
	if(codec != C_CDR)
	{
		char *text = rosmarshal_schema(its);
		m_layout = text ? marshal_parser_from_c_code(text, 0, TRUE) : NULL; m_schema = text ? marshal_parser_from_c_code(text, 0, FALSE) : NULL;
		if(!m_layout || !m_schema) { fprintf(stderr, "schema generation failed\n"); return 1; }
		m_to_m = marshal_transform_create(m_layout, m_schema, TRUE, FALSE); m_to_c = marshal_transform_create(m_schema, m_layout, FALSE, TRUE);
		free(text);
	}
	open_session(is_pub, atoi(argv[7]));
	rc = is_pub ? run_pub(atof(argv[6])) : run_sub();
	z_drop(z_move(session));
	return rc;
}
