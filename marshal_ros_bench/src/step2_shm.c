/* Step 2: two processes with POSIX shared memory.
   Publisher: C struct with the ROS layout -> Marshal (transform) -> serialize into the SHM segment.
   Subscriber: static handle (verify) -> zero-copy reads -> optional copy into a C struct. The subscriber is
   a fork of the publisher. It maps the segment at a different address.
   The program then does tests that update data in position and tests that make a message larger.
   usage: step2_shm [image_w image_h cloud_points iterations] */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <time.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <marshal_msg_schemas/ros_msgs.h>
#include "marshal.h"

static int failures = 0, quiet = 0;
static const char *who = "pub";
#define CHECK(cond, ...) do { if(quiet) { if(!(cond)) failures++; break; } if(cond) printf("  [%s] ok   ", who); else { printf("  [%s] FAIL ", who); failures++; } printf(__VA_ARGS__); printf("\n"); } while(0)
#define INFO(...) do { printf("  [%s] info ", who); printf(__VA_ARGS__); printf("\n"); } while(0)

static double now_us(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec * 1e6 + t.tv_nsec / 1e3; }
static int pipe_pc[2], pipe_cp[2];
static void send_u64(int fd, uint64_t v) { if(write(fd, &v, sizeof v) != sizeof v) exit(3); }
static uint64_t recv_u64(int fd) { uint64_t v; if(read(fd, &v, sizeof v) != sizeof v) exit(3); return v; }
static uint64_t fnv(const uint8_t *p, size_t n) { uint64_t h = 1469598103934665603ull; while(n--) h = (h ^ *p++) * 1099511628211ull; return h; }
static size_t align_of(const void *p) { uintptr_t a = (uintptr_t)p; a &= -a; return a > 4096 ? 4096 : a; }

typedef enum { MSG_POSE, MSG_IMAGE, MSG_CLOUD } MsgKind;
typedef struct {
	MsgKind kind;
	const char *name, *schema;
	void *c_msg; size_t c_size;
	uint8_t *payload; size_t payload_size; /* large data array (NULL for pose) */
	sensor_msgs_Image img; sensor_msgs_PointCloud2 cloud; geometry_msgs_PoseStamped pose;
	sensor_msgs_PointField fields[4];
} Msg;

static void make_msg(Msg *m, MsgKind kind, uint32_t w, uint32_t h, uint32_t points)
{
	size_t i;
	memset(m, 0, sizeof *m);
	m->kind = kind;
	if(kind == MSG_POSE)
	{
		geometry_msgs_PoseStamped p = {{{1700000000, 123456789}, {"map", 3, 4}}, {{1.5, -2.25, 3.0}, {0.0, 0.0, 0.7071068, 0.7071068}}};
		m->pose = p; m->name = "PoseStamped"; m->schema = schema_pose_stamped; m->c_msg = &m->pose; m->c_size = sizeof m->pose;
	} else if(kind == MSG_IMAGE)
	{
		sensor_msgs_Image *im = &m->img;
		im->header.stamp.sec = 42; im->header.frame_id.data = "camera_optical"; im->header.frame_id.size = 14; im->header.frame_id.capacity = 15;
		im->height = h; im->width = w; im->encoding.data = "rgb8"; im->encoding.size = 4; im->encoding.capacity = 5; im->step = w * 3;
		im->data.size = im->data.capacity = (size_t)w * h * 3; im->data.data = malloc(im->data.size);
		for(i = 0; i < im->data.size; i++) im->data.data[i] = (uint8_t)(i * 31 + 7);
		m->name = "Image"; m->schema = schema_image; m->c_msg = im; m->c_size = sizeof *im; m->payload = im->data.data; m->payload_size = im->data.size;
	} else
	{
		sensor_msgs_PointCloud2 *c = &m->cloud;
		sensor_msgs_PointField f[4] = {{{"x", 1, 2}, 0, 7, 1}, {{"y", 1, 2}, 4, 7, 1}, {{"z", 1, 2}, 8, 7, 1}, {{"intensity", 9, 10}, 12, 7, 1}};
		memcpy(m->fields, f, sizeof f);
		c->header.stamp.sec = 7; c->header.frame_id.data = "lidar"; c->header.frame_id.size = 5; c->header.frame_id.capacity = 6;
		c->height = 1; c->width = points; c->fields.data = m->fields; c->fields.size = c->fields.capacity = 4;
		c->point_step = 16; c->row_step = 16 * points; c->is_dense = true;
		c->data.size = c->data.capacity = (size_t)points * 16; c->data.data = malloc(c->data.size);
		for(i = 0; i < c->data.size / 4; i++) ((float *)c->data.data)[i] = (float)i * 0.25f;
		m->name = "PointCloud2"; m->schema = schema_pointcloud2; m->c_msg = c; m->c_size = sizeof *c; m->payload = c->data.data; m->payload_size = c->data.size;
	}
}

/* --- functions that read data in the subscriber: they return a pointer to the large payload in the handle, or NULL --- */
static MarshalAllocationID stamp_id(MarshalHandleHeader *s)
{
	MarshalAccessReturnCode rc;
	return marshal_pointer_get(s, marshal_pointer_root_get(s, "header", &rc), "stamp", &rc);
}

static uint8_t *sub_read(Msg *m, MarshalHandleHeader *s, size_t *payload_size)
{
	MarshalAccessReturnCode rc;
	MarshalAllocationID hdr = marshal_pointer_root_get(s, "header", &rc), id;
	MarshalTypeID type; uint32 dims[MARSHAL_LIMIT_ALLOCATION_DIMENSIONS_FOLD_MAX]; uint folds;
	char *frame = marshal_text_get(s, hdr, "frame_id", NULL, &rc);
	*payload_size = 0;
	if(m->kind == MSG_POSE)
	{
		MarshalAllocationID pose = marshal_pointer_root_get(s, "pose", &rc);
		MarshalAllocationID pos = marshal_pointer_get(s, pose, "position", &rc), ori = marshal_pointer_get(s, pose, "orientation", &rc);
		CHECK(frame && !strcmp(frame, "map"), "frame_id \"%s\"", frame ? frame : "(null)");
		CHECK(marshal_real64_get(s, pos, "x", 0, NULL) == 1.5 && marshal_real64_get(s, pos, "z", 0, NULL) == 3.0 && marshal_real64_get(s, ori, "w", 0, NULL) == 0.7071068, "pose x/z/w values");
		return NULL;
	}
	if(m->kind == MSG_IMAGE)
	{
		char *enc = marshal_text_root_get(s, "encoding", NULL, &rc);
		CHECK(frame && !strcmp(frame, "camera_optical") && enc && !strcmp(enc, "rgb8") && marshal_uint32_root_get(s, "width", 0, NULL) == m->img.width, "frame_id/encoding/width");
	} else
	{
		MarshalAllocationID fid = marshal_pointer_root_get(s, "fields", &rc);
		size_t fsize; MarshalTypeID ft; uint8 *fp = marshal_allocation_get(s, fid, &fsize, &ft, dims, &folds);
		CHECK(frame && !strcmp(frame, "lidar") && marshal_uint32_root_get(s, "point_step", 0, NULL) == 16 && fp != NULL, "frame_id/point_step/fields[] (fields alloc %zu bytes)", fsize);
	}
	id = marshal_pointer_root_get(s, "data", &rc);
	return marshal_allocation_get(s, id, payload_size, &type, dims, &folds);
}

static void run_subscriber(Msg *m, const char *shm_name, int iterations)
{
	int fd; size_t size, psize; uint8_t *map, *payload; void *pad;
	MarshalHandleHeader stack, *s = NULL;
	double t0, t_verify, t_noverify, t_read, t_copyout = -1;
	int i;
	who = "sub";
	size = recv_u64(pipe_pc[0]);
	fd = shm_open(shm_name, O_RDWR, 0600);
	map = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
	{	/* make sure that the subscriber and the publisher use different addresses for the segment */
		uint64_t pub_addr = recv_u64(pipe_pc[0]);
		if((uint64_t)(uintptr_t)map == pub_addr)
		{
			pad = map;
			map = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
			munmap(pad, size);
		}
		INFO("mapped %zu bytes at %p", size, (void *)map);
		CHECK((uint64_t)(uintptr_t)map != pub_addr, "subscriber mapping address differs from publisher's");
	}

	t0 = now_us(); for(i = 0; i < iterations; i++) s = marshal_handle_create_static(&stack, map, size, MARSHAL_VL_VERIFY_SILENT); t_verify = (now_us() - t0) / iterations;
	CHECK(s != NULL, "static handle over shm (verified): %.1f us/attach", t_verify);
	if(!s) { send_u64(pipe_cp[1], 0); return; }
	t0 = now_us(); for(i = 0; i < iterations; i++) s = marshal_handle_create_static(&stack, map, size, MARSHAL_VL_NONE); t_noverify = (now_us() - t0) / iterations;
	INFO("static handle attach without verify: %.2f us", t_noverify);

	payload = sub_read(m, s, &psize);
	quiet = 1; t0 = now_us(); for(i = 0; i < iterations; i++) sub_read(m, s, &psize); quiet = 0; t_read = (now_us() - t0) / iterations;
	INFO("field lookups (all checked fields): %.2f us", t_read);
	if(m->payload)
	{
		uint8_t *expect = malloc(m->payload_size); size_t k;
		Msg tmp; make_msg(&tmp, m->kind, m->img.width, m->img.height, m->cloud.width); /* calculate the expected pattern again, independently */
		memcpy(expect, tmp.payload, m->payload_size);
		CHECK(payload && psize == m->payload_size, "payload allocation: %zu bytes", psize);
		CHECK(payload >= map && payload + psize <= map + size, "payload pointer is inside the shm mapping (zero-copy)");
		CHECK(payload && fnv(payload, psize) == fnv(expect, psize), "payload bytes identical (checksum, read in place)");
		INFO("payload pointer alignment: %zu bytes%s", align_of(payload), m->kind == MSG_CLOUD && align_of(payload) < 4 ? "  <-- float32 fields misaligned" : "");
		for(k = 0; k < 0; k++); free(expect); free(tmp.payload);
	}
	/* copy path: Marshal -> ROS C struct (necessary for a subscriber callback that cannot use Marshal) */
	{
		MarshalHandleHeader *layout = marshal_parser_from_c_code((char *)m->schema, 0, TRUE);
		void *cache = marshal_transform_create(s, layout, FALSE, TRUE);
		uint8_t out[256];
		if(cache)
		{
			int n = m->payload ? (iterations > 20 ? 20 : iterations) : iterations, ok = 1;
			t0 = now_us();
			for(i = 0; i < n; i++) { memset(out, 0, sizeof out); ok &= marshal_transform(cache, s, layout, NULL, out); }
			t_copyout = (now_us() - t0) / n; /* Each iteration leaks the allocations of the transform. This is permitted only because this code is for measurement. */
			CHECK(ok, "copy-out to ROS C struct: %.1f us", t_copyout);
			if(m->kind == MSG_POSE) { geometry_msgs_PoseStamped *p = (void *)out;
				CHECK(p->header.frame_id.size == 3, "copy-out String.size == strlen (got %zu)", p->header.frame_id.size); }
			marshal_transform_destroy(cache);
		} else CHECK(0, "copy-out transform compiled");
		marshal_handle_free(layout);
	}

	/* Update test: wait until the publisher changes the shared memory, then read again through the same handle. */
	send_u64(pipe_cp[1], 1);
	recv_u64(pipe_pc[0]);
	{
		int32 sec = marshal_int32_get(s, stamp_id(s), "sec", -1, NULL);
		CHECK(sec == 999, "sees publisher's in-place stamp.sec update without re-attach (sec=%d)", sec);
		if(m->payload) { payload = sub_read(m, s, &psize); CHECK(payload && payload[0] == 0x5A, "sees publisher's in-place payload write"); }
	}
	send_u64(pipe_cp[1], 2);
	recv_u64(pipe_pc[0]); /* the publisher tried to make the message larger, thus verify the shared bytes again */
	s = marshal_handle_create_static(&stack, map, size, MARSHAL_VL_VERIFY_SILENT);
	CHECK(s != NULL, "shm buffer still valid after publisher's growth attempt");
	if(s)
	{
		char *frame = marshal_text_get(s, marshal_pointer_root_get(s, "header", NULL), "frame_id", NULL, NULL);
		INFO("frame_id seen by subscriber after publisher's grow attempt: \"%s\"", frame ? frame : "(null)");
	}
	send_u64(pipe_cp[1], 3);
	munmap(map, size); close(fd);
}

static void run(MsgKind kind, uint32_t w, uint32_t h, uint32_t points, int iterations)
{
	Msg m; MarshalHandleHeader *layout, *dst = NULL, stack, *s;
	void *cache; size_t size; uint8_t *map; int fd, i; pid_t pid;
	double t0, t_transform, t_serialize, t_memcpy = 0;
	char shm_name[64];
	make_msg(&m, kind, w, h, points);
	printf("\n== %s%s\n", m.name, kind == MSG_IMAGE ? " (rgb8)" : kind == MSG_CLOUD ? " (xyz+intensity float32)" : "");
	if(m.payload) printf("   payload %zu bytes\n", m.payload_size);
	snprintf(shm_name, sizeof shm_name, "/marshal_ros_test_%d", (int)getpid());
	if(pipe(pipe_pc) || pipe(pipe_cp)) exit(2);
	pid = fork();
	if(pid == 0) { failures = 0; close(pipe_pc[1]); close(pipe_cp[0]); run_subscriber(&m, shm_name, iterations); fflush(stdout); _exit(failures != 0); }
	close(pipe_pc[0]); close(pipe_cp[1]);
	who = "pub";

	layout = marshal_parser_from_c_code((char *)m.schema, 0, TRUE);
	cache = marshal_transform_create(layout, marshal_parser_from_c_code((char *)m.schema, 0, FALSE), TRUE, FALSE);
	/* each iteration makes a new dynamic handle, the same as a publisher for each message */
	t0 = now_us();
	for(i = 0; i < iterations; i++)
	{
		MarshalHandleHeader *d = marshal_parser_from_c_code((char *)m.schema, m.payload_size + 4096, FALSE);
		if(!marshal_transform(cache, layout, d, m.c_msg, NULL)) { CHECK(0, "transform C -> Marshal"); exit(1); }
		if(dst) marshal_handle_free(dst);
		dst = d;
	}
	t_transform = (now_us() - t0) / iterations;
	CHECK(dst != NULL, "C struct -> Marshal handle (incl. schema parse): %.1f us", t_transform);
	size = marshal_handle_write_buffer_size(dst);
	fd = shm_open(shm_name, O_CREAT | O_RDWR | O_TRUNC, 0600);
	if(fd < 0 || ftruncate(fd, size)) { perror("shm"); exit(2); }
	map = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
	t0 = now_us(); for(i = 0; i < iterations; i++) marshal_handle_write_buffer(dst, map); t_serialize = (now_us() - t0) / iterations;
	INFO("serialized into shm: %zu bytes (overhead %zd bytes over payload), %.1f us", size, (ssize_t)size - (ssize_t)m.payload_size, t_serialize);
	if(m.payload)
	{
		uint8_t *tmp = malloc(m.payload_size);
		t0 = now_us(); for(i = 0; i < iterations; i++) { memcpy(tmp, m.payload, m.payload_size); __asm__ volatile("" ::: "memory"); } t_memcpy = (now_us() - t0) / iterations;
		INFO("baseline: plain memcpy of payload %.1f us (one copy, what CDR serialize costs at minimum)", t_memcpy);
		free(tmp);
	}
	send_u64(pipe_pc[1], size);
	send_u64(pipe_pc[1], (uint64_t)(uintptr_t)map);

	recv_u64(pipe_cp[0]); /* the subscriber completed the read */
	/* Update in position: use a static handle on the memory map of the publisher, with the read-only flags cleared. */
	s = marshal_handle_create_static(&stack, map, size, MARSHAL_VL_VERIFY_SILENT);
	{
		MarshalAccessReturnCode rc = marshal_int32_set(s, stamp_id(s), "sec", 999);
		CHECK(rc == MARSHAL_ARC_ERROR_HANDLE_WRITE_PROTECTED, "stock static handle rejects writes (rc=%d)", rc);
		s->flags &= ~(MARSHAL_HF_STATIC_DATA | MARSHAL_HF_BASE_WRITE_PROTECTED_DATA); /* for this test only: permit writes to the data */
		rc = marshal_int32_set(s, stamp_id(s), "sec", 999);
		CHECK(rc == MARSHAL_ARC_SUCCESS, "with flags cleared, in-place stamp.sec write (rc=%d)", rc);
		if(m.payload)
		{
			size_t ps; uint8_t *dstp; double tr;
			quiet = 1;
			t0 = now_us();
			for(i = 0; i < iterations; i++) /* publish again into the same SHM block, with a new stamp and a new payload */
			{
				marshal_int32_set(s, stamp_id(s), "sec", 1000 + i);
				dstp = sub_read(&m, s, &ps);
				memcpy(dstp, m.payload, ps);
			}
			tr = (now_us() - t0) / iterations;
			quiet = 0;
			INFO("in-place republish (set stamp + memcpy payload into shm): %.1f us  vs full rebuild+serialize %.1f us", tr, t_transform + t_serialize);
			marshal_int32_set(s, stamp_id(s), "sec", 999);
			sub_read(&m, s, &ps)[0] = 0x5A;
		}
	}
	send_u64(pipe_pc[1], 1);
	recv_u64(pipe_cp[0]);
	/* Growth test: a longer frame_id does not fit in the available space. */
	{
		MarshalAccessReturnCode rc = marshal_text_set(s, marshal_pointer_root_get(s, "header", NULL), "frame_id", "a_much_longer_frame_id_than_before");
		char *mine = marshal_text_get(s, marshal_pointer_root_get(s, "header", NULL), "frame_id", NULL, NULL);
		INFO("publisher set a longer frame_id: rc=%d, publisher now reads \"%s\"", rc, mine ? mine : "(null)");
		INFO("frame_id string %s the shm mapping", mine && (uint8_t *)mine >= map && (uint8_t *)mine < map + size ? "is inside" : "is NOT inside (went to process-local heap)");
	}
	send_u64(pipe_pc[1], 2);
	recv_u64(pipe_cp[0]);
	{ int st; waitpid(pid, &st, 0); if(!WIFEXITED(st) || WEXITSTATUS(st)) { failures++; printf("  [pub] subscriber exited with status %d\n", st); } }
	munmap(map, size); close(fd); shm_unlink(shm_name);
	close(pipe_pc[1]); close(pipe_cp[0]);
	if(m.payload) free(m.payload);
}

int main(int argc, char **argv)
{
	uint32_t w = argc > 1 ? atoi(argv[1]) : 1920, h = argc > 2 ? atoi(argv[2]) : 1080, pts = argc > 3 ? atoi(argv[3]) : 262144;
	int it = argc > 4 ? atoi(argv[4]) : 50;
	setvbuf(stdout, NULL, _IOLBF, 0);
	run(MSG_POSE, 0, 0, 0, it * 20);
	run(MSG_IMAGE, w, h, 0, it);
	run(MSG_CLOUD, 0, 0, pts, it);
	printf("\n%d publisher-side failure(s) (subscriber failures are reported via exit status)\n", failures);
	return failures != 0;
}
