/* Measure each step of the Marshal publish path in one process, with no transport.
   The steps for each message are:
   1. Parse the schema.
   2. Transform the C struct into a dynamic handle.
   3. Calculate the size.
   4. Write into a destination buffer, which simulates the SHM block.
   usage: pubprof [iterations] */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <time.h>
#include <sys/resource.h>
static long minflt(void) { struct rusage r; getrusage(RUSAGE_SELF, &r); return r.ru_minflt; }
#define BARRIER(p) __asm__ volatile("" :: "r"(p) : "memory")
#include <marshal_msg_schemas/ros_msgs.h>
#include "marshal.h"
#include "marshal_inbuffer.h"

static double now_us(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec * 1e6 + t.tv_nsec / 1e3; }
static int cmpd(const void *a, const void *b) { double x = *(const double *)a, y = *(const double *)b; return x < y ? -1 : x > y; }
static double median(double *v, int n) { qsort(v, n, sizeof *v, cmpd); return v[n / 2]; }

static geometry_msgs_PoseStamped pose = {{{1, 2}, {"map", 3, 4}}, {{1.5, -2.25, 3.0}, {0.0, 0.0, 0.7071068, 0.7071068}}};
static sensor_msgs_Image img; static sensor_msgs_PointCloud2 cloud; static sensor_msgs_PointField fields[4] = {{{"x", 1, 2}, 0, 7, 1}, {{"y", 1, 2}, 4, 7, 1}, {{"z", 1, 2}, 8, 7, 1}, {{"intensity", 9, 10}, 12, 7, 1}};

static void setup(void)
{
	size_t i;
	img.header.frame_id.data = "camera_optical"; img.header.frame_id.size = 14; img.header.frame_id.capacity = 15;
	img.height = 1080; img.width = 1920; img.encoding.data = "rgb8"; img.encoding.size = 4; img.encoding.capacity = 5; img.step = 1920 * 3;
	img.data.size = img.data.capacity = 1920 * 1080 * 3; img.data.data = malloc(img.data.size);
	for(i = 0; i < img.data.size; i++) img.data.data[i] = (uint8_t)(i * 31 + 7);
	cloud.header.frame_id.data = "lidar"; cloud.header.frame_id.size = 5; cloud.header.frame_id.capacity = 6;
	cloud.height = 1; cloud.width = 262144; cloud.fields.data = fields; cloud.fields.size = cloud.fields.capacity = 4;
	cloud.point_step = 16; cloud.row_step = 16 * 262144; cloud.is_dense = true;
	cloud.data.size = cloud.data.capacity = 262144 * 16; cloud.data.data = malloc(cloud.data.size);
	for(i = 0; i < cloud.data.size / 4; i++) ((float *)cloud.data.data)[i] = (float)i * 0.25f;
}

static void profile(const char *name, const char *schema, void *msg, size_t payload, int it)
{
	MarshalHandleHeader *layout = marshal_parser_from_c_code((char *)schema, 0, TRUE);
	void *cache = marshal_transform_create(layout, marshal_parser_from_c_code((char *)schema, 0, FALSE), TRUE, FALSE);
	double *tp = calloc(it, 8), *tt = calloc(it, 8), *ts = calloc(it, 8), *tw = calloc(it, 8), *tm = calloc(it, 8), *tf = calloc(it, 8);
	long faults_parse = 0, faults_transform = 0;
	uint8_t *dst = NULL, *src_copy = payload ? malloc(payload) : NULL; size_t size = 0; int i;
	for(i = 0; i < it; i++)
	{
		MarshalHandleHeader *h; double t0 = now_us(), t1, t2, t3, t4, t5; long f0 = minflt(), f1;
		h = marshal_parser_from_c_code((char *)schema, payload + 4096, FALSE); t1 = now_us();
		f1 = minflt();
		if(!marshal_transform(cache, layout, h, msg, NULL)) { printf("transform failed\n"); exit(1); } t2 = now_us();
		faults_parse += f1 - f0; faults_transform += minflt() - f1;
		size = marshal_handle_write_buffer_size(h); t3 = now_us();
		if(!dst) dst = malloc(size + 64);
		marshal_handle_write_buffer(h, dst); t4 = now_us();
		marshal_handle_free(h); t5 = now_us();
		tp[i] = t1 - t0; tt[i] = t2 - t1; ts[i] = t3 - t2; tw[i] = t4 - t3; tf[i] = t5 - t4;
	}
	printf("%-12s parse %7.1f  transform %7.1f  size %6.1f  write %7.1f  free %6.1f  | total %7.1f us  (%zu bytes)\n", name,
		median(tp, it), median(tt, it), median(ts, it), median(tw, it), median(tf, it),
		median(tp, it) + median(tt, it) + median(ts, it) + median(tw, it) + median(tf, it), size);
	printf("             page faults per msg: parse %ld, transform %ld\n", faults_parse / it, faults_transform / it);
	/* in-buffer path: parse the schema one time, then build each message directly in the same destination buffer */
	{
		MarshalHandleHeader *schema_h = marshal_parser_from_c_code((char *)schema, 0, FALSE), stack, *h;
		uint8_t *buf; double *tb = calloc(it, 8); size_t used = 0; long f = 0;
		{	/* Get the buffer size the same as a publisher: build one message and use next_size. This size includes the alignment pads. */
			uint8_t *probe = malloc(size + 65536);
			h = marshal_handle_create_in_buffer(&stack, schema_h, probe, size + 65536);
			marshal_transform(cache, layout, h, msg, NULL);
			size = marshal_handle_in_buffer_next_size(h);
			marshal_handle_free(h); free(probe);
		}
		buf = malloc(size);
		for(i = 0; i < it; i++)
		{
			double t0 = now_us(); long f0 = minflt();
			h = marshal_handle_create_in_buffer(&stack, schema_h, buf, size);
			if(!h || !marshal_transform(cache, layout, h, msg, NULL)) { printf("in-buffer failed\n"); exit(1); }
			used = marshal_handle_in_buffer_finish(h);
			marshal_handle_free(h);
			tb[i] = now_us() - t0; f += minflt() - f0;
		}
		printf("%-12s in-buffer total %7.1f us  (used %zu of %zu, page faults/msg %ld)\n", name, median(tb, it), used, size, f / it);
		free(buf); free(tb); marshal_handle_free(schema_h);
	}
	free(dst); free(src_copy);
}

int main(int argc, char **argv)
{
	int it = argc > 1 ? atoi(argv[1]) : 50;
	setup();
	{ /* reference: memcpy to a destination that is not in the CPU cache, the same as a new SHM block */
		double v[64]; int i; for(i = 0; i < 20; i++) { uint8_t *d = malloc(img.data.size); double t0 = now_us(); memcpy(d, img.data.data, img.data.size); BARRIER(d); v[i] = now_us() - t0; free(d); }
		printf("baseline memcpy image payload, cold dst: %.1f us\n", median(v, 20));
		{ uint8_t *d = malloc(img.data.size); memset(d, 0, img.data.size); for(i = 0; i < 20; i++) { double t0 = now_us(); memcpy(d, img.data.data, img.data.size); BARRIER(d); v[i] = now_us() - t0; } free(d); }
		printf("baseline memcpy image payload, warm dst: %.1f us\n", median(v, 20));
	}
	profile("PoseStamped", schema_pose_stamped, &pose, 0, it * 20);
	profile("Image", schema_image, &img, img.data.size, it);
	profile("PointCloud2", schema_pointcloud2, &cloud, cloud.data.size, it);
	return 0;
}
