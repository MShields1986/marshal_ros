/* The C structs have the same layout as the output of rosidl_generator_c for the ROS 2 messages in the
   tests. Each struct has the equivalent Marshal schema text. Strings and sequences use the
   {data, size, capacity} members of rosidl.

   PoseStamped, Image and PointCloud2 were written manually. A future rosidl generator can make these
   schemas for all .msg files. Strings use the declaration "char *[x_size + 1]x". The Marshal text length
   includes the NUL at the end, but the rosidl size does not include it. */
#ifndef ROS_MSGS_H
#define ROS_MSGS_H
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

typedef struct { char *data; size_t size; size_t capacity; } rosidl_String;
typedef struct { uint8_t *data; size_t size; size_t capacity; } rosidl_U8Seq;

typedef struct { int32_t sec; uint32_t nanosec; } builtin_interfaces_Time;
typedef struct { builtin_interfaces_Time stamp; rosidl_String frame_id; } std_msgs_Header;

typedef struct { double x, y, z; } geometry_msgs_Point;
typedef struct { double x, y, z, w; } geometry_msgs_Quaternion;
typedef struct { geometry_msgs_Point position; geometry_msgs_Quaternion orientation; } geometry_msgs_Pose;
typedef struct { std_msgs_Header header; geometry_msgs_Pose pose; } geometry_msgs_PoseStamped;

typedef struct {
	std_msgs_Header header;
	uint32_t height;
	uint32_t width;
	rosidl_String encoding;
	uint8_t is_bigendian;
	uint32_t step;
	rosidl_U8Seq data;
} sensor_msgs_Image;

typedef struct { rosidl_String name; uint32_t offset; uint8_t datatype; uint32_t count; } sensor_msgs_PointField;
typedef struct { sensor_msgs_PointField *data; size_t size; size_t capacity; } sensor_msgs_PointField_Seq;

typedef struct {
	std_msgs_Header header;
	uint32_t height;
	uint32_t width;
	sensor_msgs_PointField_Seq fields;
	bool is_bigendian;
	uint32_t point_step;
	uint32_t row_step;
	rosidl_U8Seq data;
	bool is_dense;
} sensor_msgs_PointCloud2;

#define SCHEMA_TIME_HEADER \
	"struct{\n" \
	"	int32 sec;\n" \
	"	uint32 nanosec;\n" \
	"}Time;\n" \
	"struct{\n" \
	"	Time stamp;\n" \
	"	char *[frame_id_size + 1]frame_id;\n" \
	"	uint64 frame_id_size;\n" \
	"	uint64 frame_id_capacity;\n" \
	"}Header;\n"

static const char *schema_pose_stamped =
	SCHEMA_TIME_HEADER
	"struct{\n"
	"	double x;\n"
	"	double y;\n"
	"	double z;\n"
	"}Point;\n"
	"struct{\n"
	"	double x;\n"
	"	double y;\n"
	"	double z;\n"
	"	double w;\n"
	"}Quaternion;\n"
	"struct{\n"
	"	Point position;\n"
	"	Quaternion orientation;\n"
	"}Pose;\n"
	"struct{\n"
	"	Header header;\n"
	"	Pose pose;\n"
	"}root;\n";

static const char *schema_image =
	SCHEMA_TIME_HEADER
	"struct{\n"
	"	Header header;\n"
	"	uint32 height;\n"
	"	uint32 width;\n"
	"	char *[encoding_size + 1]encoding;\n"
	"	uint64 encoding_size;\n"
	"	uint64 encoding_capacity;\n"
	"	uint8 is_bigendian;\n"
	"	uint32 step;\n"
	"	uint8 *[data_size]data;\n"
	"	uint64 data_size;\n"
	"	uint64 data_capacity;\n"
	"}root;\n";

static const char *schema_pointcloud2 =
	SCHEMA_TIME_HEADER
	"struct{\n"
	"	char *[name_size + 1]name;\n"
	"	uint64 name_size;\n"
	"	uint64 name_capacity;\n"
	"	uint32 offset;\n"
	"	uint8 datatype;\n"
	"	uint32 count;\n"
	"}PointField;\n"
	"struct{\n"
	"	Header header;\n"
	"	uint32 height;\n"
	"	uint32 width;\n"
	"	PointField *[fields_size]fields;\n"
	"	uint64 fields_size;\n"
	"	uint64 fields_capacity;\n"
	"	boolean is_bigendian;\n"
	"	uint32 point_step;\n"
	"	uint32 row_step;\n"
	"	uint8 *[data_size]data;\n"
	"	uint64 data_size;\n"
	"	uint64 data_capacity;\n"
	"	boolean is_dense;\n"
	"}root;\n";

#endif
