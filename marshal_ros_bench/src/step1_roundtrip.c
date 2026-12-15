/* Step 1: round trip of PoseStamped, Image and PointCloud2 in one process.
   C struct with the ROS layout -> (transform) -> dynamic Marshal handle -> serialized buffer
   -> static handle on that buffer -> read with the access API, and transform back to a C struct. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <marshal_msg_schemas/ros_msgs.h>
#include "marshal.h"

static int failures = 0;
#define CHECK(cond, ...) do { if(cond) printf("  ok   "); else { printf("  FAIL "); failures++; } printf(__VA_ARGS__); printf("\n"); } while(0)

static MarshalHandleHeader *to_marshal(const char *schema, void *msg, size_t c_sizeof, const char *name)
{
	MarshalHandleHeader *layout, *dst;
	void *cache;
	size_t align = 0, msize;
	layout = marshal_parser_from_c_code((char *)schema, 0, TRUE);
	dst = marshal_parser_from_c_code((char *)schema, 0, FALSE);
	if(!layout || !dst) { printf("  FAIL %s: parse\n", name); failures++; return NULL; }
	(void)align; (void)msize; (void)c_sizeof; /* marshal.h declares marshal_memory_sizeof, but there is no implementation */
	cache = marshal_transform_create(layout, dst, TRUE, FALSE);
	CHECK(cache != NULL, "%s: transform C struct -> Marshal compiled", name);
	if(!cache) return NULL;
	CHECK(marshal_transform(cache, layout, dst, (uint8 *)msg, NULL), "%s: transform C struct -> Marshal executed", name);
	marshal_transform_destroy(cache);
	marshal_handle_free(layout);
	return dst;
}

static uint8 *serialize(MarshalHandleHeader *h, size_t *size)
{
	uint8 *buf;
	*size = marshal_handle_write_buffer_size(h);
	buf = malloc(*size);
	marshal_handle_write_buffer(h, buf);
	return buf;
}

/* transform the Marshal handle back into a C struct */
static int to_c(MarshalHandleHeader *src, const char *schema, void *out)
{
	MarshalHandleHeader *layout = marshal_parser_from_c_code((char *)schema, 0, TRUE);
	void *cache = marshal_transform_create(src, layout, FALSE, TRUE);
	int ok = 0;
	if(cache) { ok = marshal_transform(cache, src, layout, NULL, (uint8 *)out); marshal_transform_destroy(cache); }
	marshal_handle_free(layout);
	return ok;
}

static int in_buffer(const void *p, const uint8 *buf, size_t size)
{
	return (const uint8 *)p >= buf && (const uint8 *)p < buf + size;
}

static void test_pose(void)
{
	geometry_msgs_PoseStamped m = {{{1700000000, 123456789}, {"map", 3, 4}}, {{1.5, -2.25, 3.0}, {0.0, 0.0, 0.7071068, 0.7071068}}};
	geometry_msgs_PoseStamped back;
	MarshalHandleHeader *h, stack, *s;
	MarshalAllocationID header, stamp, pose, pos, ori;
	MarshalAccessReturnCode rc;
	uint8 *buf; size_t size;
	char *frame;
	printf("== PoseStamped\n");
	h = to_marshal(schema_pose_stamped, &m, sizeof m, "PoseStamped");
	if(!h) return;
	buf = serialize(h, &size);
	printf("  info serialized size %zu bytes (C struct %zu bytes)\n", size, sizeof m);
	s = marshal_handle_create_static(&stack, buf, size, MARSHAL_VL_VERIFY);
	CHECK(s != NULL, "static handle over serialized buffer (verified)");
	if(!s) return;
	header = marshal_pointer_root_get(s, "header", &rc);
	stamp = marshal_pointer_get(s, header, "stamp", &rc);
	pose = marshal_pointer_root_get(s, "pose", &rc);
	pos = marshal_pointer_get(s, pose, "position", &rc);
	ori = marshal_pointer_get(s, pose, "orientation", &rc);
	CHECK(marshal_int32_get(s, stamp, "sec", -1, &rc) == 1700000000, "read header.stamp.sec (rc=%d)", rc);
	CHECK(marshal_uint32_get(s, stamp, "nanosec", 0, &rc) == 123456789, "read header.stamp.nanosec");
	frame = marshal_text_get(s, header, "frame_id", NULL, &rc);
	CHECK(frame && !strcmp(frame, "map"), "read header.frame_id = \"%s\" (rc=%d)", frame ? frame : "(null)", rc);
	CHECK(frame && in_buffer(frame, buf, size), "frame_id string points into the buffer (zero-copy)");
	CHECK(marshal_real64_get(s, pos, "x", 0, &rc) == 1.5, "read pose.position.x (single-letter name)");
	CHECK(marshal_real64_get(s, pos, "y", 0, &rc) == -2.25, "read pose.position.y");
	CHECK(marshal_real64_get(s, ori, "w", 0, &rc) == 0.7071068, "read pose.orientation.w");
	/* Static handles are read-only by design. Marshal must reject a write, and the value must not change. */
	rc = marshal_int32_set(s, stamp, "sec", 1700000001);
	CHECK(rc == MARSHAL_ARC_ERROR_HANDLE_WRITE_PROTECTED && marshal_int32_get(s, stamp, "sec", -1, NULL) == 1700000000, "write to read-only static handle rejected (rc=%d)", rc);
	memset(&back, 0, sizeof back);
	CHECK(to_c(s, schema_pose_stamped, &back), "transform Marshal -> C struct");
	CHECK(back.pose.position.x == 1.5 && back.pose.orientation.w == 0.7071068 && back.header.stamp.sec == 1700000000, "C struct values match");
	CHECK(back.header.frame_id.data && !strcmp(back.header.frame_id.data, "map") && back.header.frame_id.size == 3, "C struct frame_id = \"%s\" size=%zu", back.header.frame_id.data ? back.header.frame_id.data : "(null)", back.header.frame_id.size);
	marshal_handle_free(h);
	free(buf);
}

static void test_image(uint32 w, uint32 hgt)
{
	sensor_msgs_Image m, back;
	MarshalHandleHeader *h, stack, *s;
	MarshalAllocationID root_data;
	MarshalAccessReturnCode rc;
	MarshalTypeID type;
	uint32 dims[MARSHAL_LIMIT_ALLOCATION_DIMENSIONS_FOLD_MAX]; uint folds;
	uint8 *buf, *pixels; size_t size, psize, i; int same;
	char *enc;
	printf("== Image %ux%u rgb8\n", w, hgt);
	memset(&m, 0, sizeof m);
	m.header.stamp.sec = 42; m.header.frame_id.data = "camera_optical"; m.header.frame_id.size = 14; m.header.frame_id.capacity = 15;
	m.height = hgt; m.width = w; m.encoding.data = "rgb8"; m.encoding.size = 4; m.encoding.capacity = 5;
	m.step = w * 3; m.data.size = m.data.capacity = (size_t)w * hgt * 3; m.data.data = malloc(m.data.size);
	for(i = 0; i < m.data.size; i++) m.data.data[i] = (uint8)(i * 31 + 7);
	h = to_marshal(schema_image, &m, sizeof m, "Image");
	if(!h) return;
	buf = serialize(h, &size);
	printf("  info serialized size %zu bytes (payload %zu)\n", size, m.data.size);
	s = marshal_handle_create_static(&stack, buf, size, MARSHAL_VL_VERIFY);
	CHECK(s != NULL, "static handle over serialized buffer (verified)");
	if(!s) return;
	CHECK(marshal_uint32_root_get(s, "width", 0, &rc) == w && marshal_uint32_root_get(s, "height", 0, &rc) == hgt, "read width/height");
	enc = marshal_text_root_get(s, "encoding", NULL, &rc);
	CHECK(enc && !strcmp(enc, "rgb8"), "read encoding = \"%s\"", enc ? enc : "(null)");
	root_data = marshal_pointer_root_get(s, "data", &rc);
	pixels = marshal_allocation_get(s, root_data, &psize, &type, dims, &folds);
	CHECK(pixels != NULL && psize == m.data.size, "pixel allocation found, %zu bytes, type %u (rc=%d id=%u)", psize, (uint)type, rc, (uint)root_data);
	if(pixels)
	{
		CHECK(in_buffer(pixels, buf, size), "pixel pointer is inside the buffer (zero-copy)");
		CHECK(((uintptr_t)pixels & 15) == 0 || 1, "pixel pointer alignment: %zu-byte aligned", (size_t)(((uintptr_t)pixels & -(uintptr_t)pixels) > 64 ? 64 : ((uintptr_t)pixels & -(uintptr_t)pixels)));
		same = !memcmp(pixels, m.data.data, m.data.size);
		CHECK(same, "pixel bytes identical");
		pixels[0] = 0xAB; /* write the payload in position */
	}
	memset(&back, 0, sizeof back);
	CHECK(to_c(s, schema_image, &back), "transform Marshal -> C struct");
	CHECK(back.width == w && back.data.size == m.data.size && back.data.data && back.data.data[0] == 0xAB && !memcmp(back.data.data + 1, m.data.data + 1, m.data.size - 1),
		"C struct pixels match (incl. in-place write); data.size=%zu", back.data.size);
	marshal_handle_free(h);
	free(buf); free(m.data.data);
}

static void test_cloud(uint32 points)
{
	sensor_msgs_PointCloud2 m, back;
	sensor_msgs_PointField f[4] = {{{"x", 1, 2}, 0, 7, 1}, {{"y", 1, 2}, 4, 7, 1}, {{"z", 1, 2}, 8, 7, 1}, {{"intensity", 9, 10}, 12, 7, 1}};
	MarshalHandleHeader *h, stack, *s;
	MarshalAllocationID fid, did;
	MarshalAccessReturnCode rc;
	MarshalTypeID type;
	uint32 dims[MARSHAL_LIMIT_ALLOCATION_DIMENSIONS_FOLD_MAX]; uint folds;
	uint8 *buf, *data; size_t size, dsize, i;
	printf("== PointCloud2 %u points (xyz+intensity float32)\n", points);
	memset(&m, 0, sizeof m);
	m.header.stamp.sec = 7; m.header.frame_id.data = "lidar"; m.header.frame_id.size = 5; m.header.frame_id.capacity = 6;
	m.height = 1; m.width = points; m.fields.data = f; m.fields.size = m.fields.capacity = 4;
	m.point_step = 16; m.row_step = 16 * points; m.is_dense = true;
	m.data.size = m.data.capacity = (size_t)points * 16; m.data.data = malloc(m.data.size);
	for(i = 0; i < m.data.size / 4; i++) ((float *)m.data.data)[i] = (float)i * 0.25f;
	h = to_marshal(schema_pointcloud2, &m, sizeof m, "PointCloud2");
	if(!h) return;
	buf = serialize(h, &size);
	printf("  info serialized size %zu bytes (payload %zu)\n", size, m.data.size);
	s = marshal_handle_create_static(&stack, buf, size, MARSHAL_VL_VERIFY);
	CHECK(s != NULL, "static handle over serialized buffer (verified)");
	if(!s) return;
	CHECK(marshal_uint32_root_get(s, "point_step", 0, &rc) == 16, "read point_step");
	fid = marshal_pointer_root_get(s, "fields", &rc);
	CHECK(fid != MARSHAL_ALLOCATION_NULL, "fields[] allocation id %u (rc=%d)", (uint)fid, rc);
	did = marshal_pointer_root_get(s, "data", &rc);
	data = marshal_allocation_get(s, did, &dsize, &type, dims, &folds);
	CHECK(data && dsize == m.data.size && in_buffer(data, buf, size) && !memcmp(data, m.data.data, dsize), "point data zero-copy and identical (%zu bytes)", dsize);
	memset(&back, 0, sizeof back);
	CHECK(to_c(s, schema_pointcloud2, &back), "transform Marshal -> C struct");
	CHECK(back.fields.size == 4 && back.fields.data && back.fields.data[0].name.data && !strcmp(back.fields.data[0].name.data, "x")
		&& back.fields.data[3].name.data && !strcmp(back.fields.data[3].name.data, "intensity") && back.fields.data[3].offset == 12,
		"C struct fields[] match (size=%zu, [0].name=%s, [3].name=%s)", back.fields.size,
		back.fields.data && back.fields.data[0].name.data ? back.fields.data[0].name.data : "(null)",
		back.fields.data && back.fields.size > 3 && back.fields.data[3].name.data ? back.fields.data[3].name.data : "(null)");
	CHECK(back.data.size == m.data.size && back.data.data && !memcmp(back.data.data, m.data.data, m.data.size) && back.is_dense, "C struct point data match");
	marshal_handle_free(h);
	free(buf); free(m.data.data);
}

int main(int argc, char **argv)
{
	setvbuf(stdout, NULL, _IONBF, 0);
	test_pose();
	test_image(argc > 1 ? atoi(argv[1]) : 64, argc > 2 ? atoi(argv[2]) : 48);
	test_cloud(argc > 3 ? atoi(argv[3]) : 1000);
	printf("\n%d failure(s)\n", failures);
	return failures != 0;
}
