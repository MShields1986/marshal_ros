/* Correctness tests for marshal_inbuffer (build-in-place publishing). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ros_msgs.h"
#include "marshal.h"
#include "marshal_inbuffer.h"

static int failures = 0;
#define CHECK(cond, ...) do { if(cond) printf("  ok   "); else { printf("  FAIL "); failures++; } printf(__VA_ARGS__); printf("\n"); } while(0)

static geometry_msgs_PoseStamped pose = {{{1700000000, 5}, {"map", 3, 4}}, {{1.5, -2.25, 3.0}, {0.0, 0.0, 0.7071068, 0.7071068}}};
static sensor_msgs_Image img; static sensor_msgs_PointCloud2 cloud;
static sensor_msgs_PointField fields[4] = {{{"x", 1, 2}, 0, 7, 1}, {{"y", 1, 2}, 4, 7, 1}, {{"z", 1, 2}, 8, 7, 1}, {{"intensity", 9, 10}, 12, 7, 1}};

static void setup(void)
{
	size_t i;
	img.header.stamp.sec = 42; img.header.frame_id.data = "camera_optical"; img.header.frame_id.size = 14; img.header.frame_id.capacity = 15;
	img.height = 48; img.width = 64; img.encoding.data = "rgb8"; img.encoding.size = 4; img.encoding.capacity = 5; img.step = 64 * 3;
	img.data.size = img.data.capacity = 64 * 48 * 3; img.data.data = malloc(img.data.size);
	for(i = 0; i < img.data.size; i++) img.data.data[i] = (uint8_t)(i * 31 + 7);
	cloud.header.stamp.sec = 7; cloud.header.frame_id.data = "lidar"; cloud.header.frame_id.size = 5; cloud.header.frame_id.capacity = 6;
	cloud.height = 1; cloud.width = 1000; cloud.fields.data = fields; cloud.fields.size = cloud.fields.capacity = 4;
	cloud.point_step = 16; cloud.row_step = 16000; cloud.is_dense = true;
	cloud.data.size = cloud.data.capacity = 16000; cloud.data.data = malloc(cloud.data.size);
	for(i = 0; i < cloud.data.size / 4; i++) ((float *)cloud.data.data)[i] = (float)i * 0.25f;
}

static uint8 *last_payload;
#define ALIGNED(p) (((size_t)(p) & (MARSHAL_ALLOCATION_ALIGNMENT - 1)) == 0)
static uint8 *abuf(size_t n) { uint8 *b = aligned_alloc(64, (n + 63) & ~(size_t)63); memset(b, 0xEE, n); return b; }

/* read back a few fields + payload through a verified static handle */
static int readback(const char *name, uint8 *buf, size_t size, const void *payload, size_t payload_size)
{
	MarshalHandleHeader stack, *s = marshal_handle_create_static(&stack, buf, size, MARSHAL_VL_VERIFY);
	MarshalAccessReturnCode rc; MarshalAllocationID hdr, st;
	if(!s) return 0;
	hdr = marshal_pointer_root_get(s, "header", &rc); st = marshal_pointer_get(s, hdr, "stamp", &rc);
	if(!strcmp(name, "PoseStamped"))
	{
		MarshalAllocationID p = marshal_pointer_get(s, marshal_pointer_root_get(s, "pose", &rc), "position", &rc);
		char *f = marshal_text_get(s, hdr, "frame_id", NULL, &rc);
		return marshal_int32_get(s, st, "sec", 0, NULL) == 1700000000 && marshal_real64_get(s, p, "y", 0, NULL) == -2.25 && f && !strcmp(f, "map");
	} else
	{
		MarshalTypeID type; uint32 dims[MARSHAL_LIMIT_ALLOCATION_DIMENSIONS_FOLD_MAX]; uint folds; size_t ps;
		uint8 *p = marshal_allocation_get(s, marshal_pointer_root_get(s, "data", &rc), &ps, &type, dims, &folds);
		last_payload = p;
		return p && ps == payload_size && !memcmp(p, payload, ps);
	}
}

static void test(const char *name, const char *schema_text, void *msg, const void *payload, size_t payload_size)
{
	MarshalHandleHeader *layout = marshal_parser_from_c_code((char *)schema_text, 0, TRUE);
	MarshalHandleHeader *schema = marshal_parser_from_c_code((char *)schema_text, 0, FALSE);
	void *cache = marshal_transform_create(layout, schema, TRUE, FALSE);
	MarshalHandleHeader *ref_h, stack, *h;
	uint8 *ref, *probe, *buf; size_t ref_size, size, used, slack; int i;
	size_t slacks[] = {0, 12, 13, 100, 4096};
	int wants_align = payload_size >= MARSHAL_ALLOCATION_ALIGN_MIN_SIZE;
	printf("== %s\n", name);
	/* classic path (dynamic handle + write_buffer): unchanged, never padded */
	ref_h = marshal_parser_from_c_code((char *)schema_text, payload_size + 4096, FALSE);
	CHECK(marshal_transform(cache, layout, ref_h, msg, NULL), "classic transform");
	ref_size = marshal_handle_write_buffer_size(ref_h); ref = malloc(ref_size); marshal_handle_write_buffer(ref_h, ref);
	CHECK(readback(name, ref, ref_size, payload, payload_size), "classic message reads back");
	/* probe: in-buffer into a big aligned buffer gives the in-buffer message size */
	probe = abuf(ref_size + (1 << 16));
	h = marshal_handle_create_in_buffer(&stack, schema, probe, ref_size + (1 << 16));
	CHECK(h && marshal_transform(cache, layout, h, msg, NULL), "probe transform");
	size = marshal_handle_in_buffer_used(h, NULL); marshal_handle_free(h);
	printf("  info header (schema) %zu bytes, classic message %zu bytes, in-buffer message %zu bytes (+%zu padding)\n", marshal_handle_header_size(schema), ref_size, size, size - ref_size);
	if(!wants_align) CHECK(size == ref_size && !memcmp(probe, ref, ref_size), "no large allocations: in-buffer bytes identical to classic");
	else CHECK(size > ref_size && size <= ref_size + 76, "payload padding between 1 and 76 bytes");
	for(i = 0; i < 5; i++)
	{
		slack = slacks[i];
		buf = abuf(size + slack);
		h = marshal_handle_create_in_buffer(&stack, schema, buf, size + slack);
		CHECK(h != NULL, "slack %zu: create_in_buffer", slack);
		if(!h) continue;
		CHECK(marshal_transform(cache, layout, h, msg, NULL), "slack %zu: transform into buffer", slack);
		used = marshal_handle_in_buffer_finish(h);
		CHECK(used == size + slack, "slack %zu: finish -> %zu (buffer full, valid)", slack, used);
		if(slack == 0) CHECK(!memcmp(buf, probe, size), "slack 0: bytes identical to probe build (despite 0xEE pre-fill)");
		last_payload = NULL;
		CHECK(used && readback(name, buf, used, payload, payload_size), "slack %zu: verified static handle reads back correctly", slack);
		if(wants_align) CHECK(ALIGNED(last_payload) && ALIGNED(last_payload - buf), "slack %zu: payload at offset %zu, %d-byte aligned", slack, (size_t)(last_payload - buf), MARSHAL_ALLOCATION_ALIGNMENT);
		if(slack) { size_t k; int zero = 1; for(k = size + MARSHAL_INBUFFER_MIN_PAD; k < used; k++) zero &= buf[k] == 0; CHECK(zero, "slack %zu: filler zeroed", slack); }
		marshal_handle_free(h); free(buf);
	}
	/* slack that cannot be padded */
	for(slack = 1; slack < MARSHAL_INBUFFER_MIN_PAD; slack += 5)
	{
		buf = abuf(size + slack);
		h = marshal_handle_create_in_buffer(&stack, schema, buf, size + slack);
		marshal_transform(cache, layout, h, msg, NULL);
		used = marshal_handle_in_buffer_finish(h);
		CHECK(used == 0, "slack %zu: finish refuses (cannot pad), returns 0", slack);
		CHECK(marshal_handle_in_buffer_used(h, NULL) == size, "slack %zu: used() reports exact message size %zu", slack, marshal_handle_in_buffer_used(h, NULL));
		CHECK(readback(name, buf, size, payload, payload_size), "slack %zu: prefix of buffer is still a valid message", slack);
		marshal_handle_free(h); free(buf);
	}
	/* overflow: buffer too small for the payload -> retry with retry_size */
	if(payload_size)
	{
		size_t small = marshal_handle_in_buffer_min_size(schema) + 64, retry; boolean over = FALSE; uint8 *big;
		buf = abuf(small);
		h = marshal_handle_create_in_buffer(&stack, schema, buf, small);
		CHECK(h != NULL, "overflow: create_in_buffer with %zu bytes", small);
		CHECK(marshal_transform(cache, layout, h, msg, NULL), "overflow: transform still succeeds");
		marshal_handle_in_buffer_used(h, &over);
		CHECK(over && marshal_handle_in_buffer_finish(h) == 0, "overflow: detected, finish returns 0");
		big = malloc(marshal_handle_write_buffer_size(h)); marshal_handle_write_buffer(h, big);
		CHECK(readback(name, big, marshal_handle_write_buffer_size(h), payload, payload_size), "overflow: write_buffer fallback is a valid message");
		retry = marshal_handle_in_buffer_retry_size(h);
		marshal_handle_free(h); free(buf); free(big);
		CHECK(retry >= size + MARSHAL_INBUFFER_MIN_PAD, "overflow: retry size %zu >= message %zu", retry, size);
		buf = abuf(retry);
		h = marshal_handle_create_in_buffer(&stack, schema, buf, retry);
		CHECK(h && marshal_transform(cache, layout, h, msg, NULL) && marshal_handle_in_buffer_used(h, NULL) == size && marshal_handle_in_buffer_finish(h) == retry, "overflow: rebuild in retry-size buffer fits, same message size");
		CHECK(readback(name, buf, retry, payload, payload_size) && (!wants_align || ALIGNED(last_payload)), "overflow: rebuilt message valid%s", wants_align ? " and aligned" : "");
		marshal_handle_free(h); free(buf);
	}
	/* next_size: a buffer of that size fits the message at every address offset, always aligned */
	{
		size_t next, off; int ok = 1, aligned = 1; uint8 *big = abuf(size + (1 << 16) + 64);
		h = marshal_handle_create_in_buffer(&stack, schema, big, size + (1 << 16));
		marshal_transform(cache, layout, h, msg, NULL);
		next = marshal_handle_in_buffer_next_size(h);
		marshal_handle_free(h);
		for(off = 0; off < 64; off++)
		{
			h = marshal_handle_create_in_buffer(&stack, schema, big + off, next);
			used = h && marshal_transform(cache, layout, h, msg, NULL) ? marshal_handle_in_buffer_finish(h) : 0;
			last_payload = NULL;
			ok &= used == next && readback(name, big + off, used, payload, payload_size);
			if(wants_align) aligned &= ALIGNED(last_payload);
			if(h) marshal_handle_free(h);
		}
		CHECK(ok && aligned, "next_size %zu (message %zu): fits and %s at all 64 buffer offsets", next, size, wants_align ? "payload aligned" : "valid");
		free(big);
	}
	/* misaligned buffer: still a valid message */
	buf = abuf(size + 200);
	h = marshal_handle_create_in_buffer(&stack, schema, buf + 3, size + 100);
	used = h && marshal_transform(cache, layout, h, msg, NULL) ? marshal_handle_in_buffer_finish(h) : 0;
	CHECK(used == size + 100 && readback(name, buf + 3, used, payload, payload_size), "buffer at odd address: valid message");
	if(h) marshal_handle_free(h);
	free(buf);
	CHECK(marshal_handle_create_in_buffer(&stack, schema, probe, marshal_handle_in_buffer_min_size(schema) - 1) == NULL, "buffer smaller than schema+root rejected");
	/* repeated builds into the same buffer */
	{
		int ok = 1;
		buf = abuf(size);
		for(i = 0; i < 100; i++)
		{
			h = marshal_handle_create_in_buffer(&stack, schema, buf, size);
			ok &= h && marshal_transform(cache, layout, h, msg, NULL) && marshal_handle_in_buffer_finish(h) == size && !memcmp(buf, probe, size);
			if(h) marshal_handle_free(h);
		}
		CHECK(ok, "100 rebuilds into the same buffer all identical");
		free(buf);
	}
	marshal_handle_free(ref_h); free(ref); free(probe);
	marshal_transform_destroy(cache); marshal_handle_free(layout); marshal_handle_free(schema);
}

int main(void)
{
	setvbuf(stdout, NULL, _IONBF, 0);
	setup();
	test("PoseStamped", schema_pose_stamped, &pose, NULL, 0);
	test("Image", schema_image, &img, img.data.data, img.data.size);
	test("PointCloud2", schema_pointcloud2, &cloud, cloud.data.data, cloud.data.size);
	printf("\n%d failure(s)\n", failures);
	return failures != 0;
}
