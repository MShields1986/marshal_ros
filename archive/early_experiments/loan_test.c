/* Loaned (zero-copy) publishing with Marshal in-buffer handles.
   The small fields are transformed from the C struct (with an empty data array), then the payload array is
   allocated directly in the buffer and linked into the root with marshal_pointer_root_set. The producer writes
   the payload in place, so Marshal never copies it.
   Checks: the loaned message equals the copy-path message after a Marshal -> C round trip, the payload is
   aligned, and compares the publish cost of both paths.
   usage: loan_test [iterations] */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <time.h>
#include "ros_msgs.h"
#include "marshal.h"
#include "marshal_inbuffer.h"

#define BARRIER(p) __asm__ volatile("" :: "r"(p) : "memory")
static int failures = 0;
#define CHECK(cond, ...) do { if(cond) printf("  ok   "); else { printf("  FAIL "); failures++; } printf(__VA_ARGS__); printf("\n"); } while(0)
static double now_us(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec * 1e6 + t.tv_nsec / 1e3; }
static int cmpd(const void *a, const void *b) { double x = *(const double *)a, y = *(const double *)b; return x < y ? -1 : x > y; }

/* producer: writes one frame of pixels (stands in for a camera driver / image filter writing its output) */
static void produce(uint8_t *dst, size_t n, uint32_t frame) { size_t i; for(i = 0; i < n; i += 4) { uint32_t v = (uint32_t)i * 2654435761u + frame; memcpy(&dst[i], &v, n - i < 4 ? n - i : 4); } }

typedef struct { const char *name, *schema; void *msg; rosidl_U8Seq *data; size_t c_size; } Case;

/* copy-out into a C struct (subscriber that wants a plain ROS message) */
static int to_c(void *cache_back, MarshalHandleHeader *schema, MarshalHandleHeader *layout, uint8 *buf, size_t size, void *out)
{
	MarshalHandleHeader st, *s = marshal_handle_create_static(&st, buf, size, MARSHAL_VL_VERIFY);
	if(!s) return 0;
	return marshal_transform(cache_back, s, layout, NULL, out);
}

static void run(Case *c, int iters)
{
	MarshalHandleHeader *layout = marshal_parser_from_c_code((char *)c->schema, 0, TRUE), *schema = marshal_parser_from_c_code((char *)c->schema, 0, FALSE), st, *h;
	void *cache = marshal_transform_create(layout, schema, TRUE, FALSE), *back = marshal_transform_create(schema, layout, FALSE, TRUE);
	size_t n = c->data->size, cap = n + (1 << 16), used, next = 0; uint8_t *src = c->data->data;
	uint8_t *buf_copy = aligned_alloc(64, cap), *buf_loan = aligned_alloc(64, cap), *payload = NULL;
	double t_copy[200], t_loan[200], t_fill[200]; int k; MarshalAllocationID id; MarshalAccessReturnCode rc;
	void *out_copy = calloc(1, c->c_size), *out_loan = calloc(1, c->c_size);
	printf("== %s (%zu byte payload)\n", c->name, n);
	memset(buf_copy, 0, cap); memset(buf_loan, 0, cap);
	for(k = 0; k < iters; k++)
	{
		double t0;
		/* copy path: the producer has written into its own buffer, Marshal copies it into the SHM chunk */
		produce(src, n, (uint32_t)k);
		t0 = now_us();
		h = marshal_handle_create_in_buffer(&st, schema, buf_copy, cap);
		marshal_transform(cache, layout, h, c->msg, NULL);
		next = marshal_handle_in_buffer_next_size(h);
		used = marshal_handle_in_buffer_finish(h);
		marshal_handle_free(h);
		BARRIER(buf_copy);
		t_copy[k] = now_us() - t0;
		/* loan path: build the message around an uninitialized payload, then the producer writes into it */
		t0 = now_us();
		c->data->data = NULL; c->data->size = 0;
		h = marshal_handle_create_in_buffer(&st, schema, buf_loan, cap);
		marshal_transform(cache, layout, h, c->msg, NULL);
		payload = marshal_allocation_allocate_raw(h, n, MARSHAL_TYPE_UINT8, &id, NULL, 0);
		rc = marshal_pointer_root_set(h, "data", id);
		c->data->data = src; c->data->size = n;
		t_loan[k] = now_us() - t0;
		t0 = now_us();
		produce(payload, n, (uint32_t)k);
		t_fill[k] = now_us() - t0;
		used = marshal_handle_in_buffer_finish(h);
		marshal_handle_free(h);
		if(k == 0)
		{
			CHECK(payload != NULL && rc == MARSHAL_ARC_SUCCESS, "loan: payload allocated in buffer and linked (rc %d)", (int)rc);
			CHECK(((size_t)payload & 63) == 0, "loan: payload 64-byte aligned (offset %zu)", (size_t)(payload - buf_loan));
			CHECK(used == cap, "loan: finish ok");
		}
	}
	/* both buffers now hold the last frame (k = iters - 1): compare after Marshal -> C */
	CHECK(to_c(back, schema, layout, buf_copy, cap, out_copy) && to_c(back, schema, layout, buf_loan, cap, out_loan), "both messages verify and transform back to C");
	{
		rosidl_U8Seq *dc = (rosidl_U8Seq *)((uint8_t *)out_copy + ((uint8_t *)c->data - (uint8_t *)c->msg));
		rosidl_U8Seq *dl = (rosidl_U8Seq *)((uint8_t *)out_loan + ((uint8_t *)c->data - (uint8_t *)c->msg));
		std_msgs_Header *hc = out_copy, *hl = out_loan;
		CHECK(dc->size == n && dl->size == n && !memcmp(dc->data, dl->data, n) && !memcmp(dl->data, src, n), "payload identical (%zu bytes)", dl->size);
		CHECK(hc->stamp.sec == hl->stamp.sec && !strcmp(hc->frame_id.data, hl->frame_id.data), "header identical (frame_id \"%s\")", hl->frame_id.data);
		if(!strcmp(c->name, "Image"))
		{
			sensor_msgs_Image *a = out_copy, *b = out_loan;
			CHECK(a->height == b->height && a->width == b->width && a->step == b->step && !strcmp(a->encoding.data, b->encoding.data), "image fields identical (%ux%u %s)", b->width, b->height, b->encoding.data);
		} else
		{
			sensor_msgs_PointCloud2 *a = out_copy, *b = out_loan;
			CHECK(a->width == b->width && a->point_step == b->point_step && a->fields.size == b->fields.size && b->fields.size == 4 && !strcmp(b->fields.data[3].name.data, "intensity"), "cloud fields identical (%zu PointFields)", b->fields.size);
		}
	}
	qsort(t_copy, iters, 8, cmpd); qsort(t_loan, iters, 8, cmpd); qsort(t_fill, iters, 8, cmpd);
	printf("  info publish cost p50: copy path %.1f us | loan path %.2f us (+ producer writes in place %.1f us, which it does anyway)\n", t_copy[iters / 2], t_loan[iters / 2], t_fill[iters / 2]);
	(void)next;
	free(buf_copy); free(buf_loan);
}

int main(int argc, char **argv)
{
	int iters = argc > 1 ? atoi(argv[1]) : 50;
	static sensor_msgs_Image img; static sensor_msgs_PointCloud2 cloud;
	static sensor_msgs_PointField fields[4] = {{{"x", 1, 2}, 0, 7, 1}, {{"y", 1, 2}, 4, 7, 1}, {{"z", 1, 2}, 8, 7, 1}, {{"intensity", 9, 10}, 12, 7, 1}};
	Case cases[2];
	setvbuf(stdout, NULL, _IONBF, 0);
	if(iters > 200) iters = 200;
	img.header.stamp.sec = 42; img.header.frame_id.data = "camera_optical"; img.header.frame_id.size = 14; img.header.frame_id.capacity = 15;
	img.height = 1080; img.width = 1920; img.encoding.data = "rgb8"; img.encoding.size = 4; img.encoding.capacity = 5; img.step = 1920 * 3;
	img.data.size = img.data.capacity = 1920 * 1080 * 3; img.data.data = malloc(img.data.size);
	cloud.header.stamp.sec = 7; cloud.header.frame_id.data = "lidar"; cloud.header.frame_id.size = 5; cloud.header.frame_id.capacity = 6;
	cloud.height = 1; cloud.width = 262144; cloud.fields.data = fields; cloud.fields.size = cloud.fields.capacity = 4;
	cloud.point_step = 16; cloud.row_step = 16 * 262144; cloud.is_dense = true;
	cloud.data.size = cloud.data.capacity = 16 * 262144; cloud.data.data = malloc(cloud.data.size);
	cases[0].name = "Image"; cases[0].schema = schema_image; cases[0].msg = &img; cases[0].data = &img.data; cases[0].c_size = sizeof img;
	cases[1].name = "PointCloud2"; cases[1].schema = schema_pointcloud2; cases[1].msg = &cloud; cases[1].data = &cloud.data; cases[1].c_size = sizeof cloud;
	run(&cases[0], iters);
	run(&cases[1], iters);
	printf("\n%d failure(s)\n", failures);
	return failures != 0;
}
