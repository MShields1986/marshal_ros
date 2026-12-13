#include <stdio.h>
#include <string.h>
#include <math.h>
#include <rosidl_typesupport_interface/macros.h>
#include <rosidl_runtime_c/string_functions.h>
#include <rosidl_runtime_c/primitives_sequence_functions.h>
#include <std_msgs/msg/string.h>
#include <geometry_msgs/msg/pose_stamped.h>
#include <sensor_msgs/msg/imu.h>
#include <nav_msgs/msg/odometry.h>
#include <sensor_msgs/msg/joint_state.h>
#include <tf2_msgs/msg/tf_message.h>
#include <geometry_msgs/msg/transform_stamped.h>
#include <sensor_msgs/msg/laser_scan.h>
#include <nav_msgs/msg/occupancy_grid.h>
#include <sensor_msgs/msg/point_cloud2.h>
#include <sensor_msgs/msg/point_field.h>
#include <sensor_msgs/msg/image.h>
#include <visualization_msgs/msg/marker_array.h>
#include <visualization_msgs/msg/marker.h>
#include <geometry_msgs/msg/point.h>
#include <std_msgs/msg/color_rgba.h>
#include "catalog.h"

#define DECLARE_TS(pkg, T) \
	const rosidl_message_type_support_t *ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, pkg, msg, T)(void); \
	const rosidl_message_type_support_t *ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, pkg, msg, T)(void);
#define TS(pkg, T) ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, pkg, msg, T), \
	ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, pkg, msg, T)
DECLARE_TS(std_msgs, String)
DECLARE_TS(geometry_msgs, PoseStamped)
DECLARE_TS(sensor_msgs, Imu)
DECLARE_TS(nav_msgs, Odometry)
DECLARE_TS(sensor_msgs, JointState)
DECLARE_TS(tf2_msgs, TFMessage)
DECLARE_TS(sensor_msgs, LaserScan)
DECLARE_TS(nav_msgs, OccupancyGrid)
DECLARE_TS(sensor_msgs, PointCloud2)
DECLARE_TS(sensor_msgs, Image)
DECLARE_TS(visualization_msgs, MarkerArray)

static void header(std_msgs__msg__Header *h, const char *frame) { h->stamp.sec = 1700000000; h->stamp.nanosec = 123456789; rosidl_runtime_c__String__assign(&h->frame_id, frame); }
static void pose(geometry_msgs__msg__Pose *p, double k) { p->position.x = 1.5 + k; p->position.y = -2.25 * k; p->position.z = 0.125; p->orientation.x = 0; p->orientation.y = 0; p->orientation.z = sin(k); p->orientation.w = cos(k); }

static void fill_string(void *m, size_t n)
{
	std_msgs__msg__String *s = m; size_t i; char *t = malloc(n + 1);
	for(i = 0; i < n; i++) t[i] = (char)('a' + i % 26);
	t[n] = 0; rosidl_runtime_c__String__assign(&s->data, t); free(t);
}
static void fill_pose(void *m, size_t n) { geometry_msgs__msg__PoseStamped *p = m; (void)n; header(&p->header, "map"); pose(&p->pose, 0.3); }
static void fill_imu(void *m, size_t n)
{
	sensor_msgs__msg__Imu *u = m; int i; (void)n;
	header(&u->header, "imu_link");
	u->orientation.x = 0.01; u->orientation.y = 0.02; u->orientation.z = 0.7; u->orientation.w = 0.71;
	u->angular_velocity.x = 0.1; u->angular_velocity.y = -0.2; u->angular_velocity.z = 0.3;
	u->linear_acceleration.x = 0.05; u->linear_acceleration.y = 0.1; u->linear_acceleration.z = 9.81;
	for(i = 0; i < 9; i++) { u->orientation_covariance[i] = i * 0.001; u->angular_velocity_covariance[i] = i * 0.002; u->linear_acceleration_covariance[i] = i * 0.003; }
}
static void fill_odom(void *m, size_t n)
{
	nav_msgs__msg__Odometry *o = m; int i; (void)n;
	header(&o->header, "odom"); rosidl_runtime_c__String__assign(&o->child_frame_id, "base_link");
	pose(&o->pose.pose, 0.7);
	o->twist.twist.linear.x = 0.5; o->twist.twist.angular.z = 0.1;
	for(i = 0; i < 36; i++) { o->pose.covariance[i] = (i % 7 == 0) ? 0.01 : 0.0001 * i; o->twist.covariance[i] = (i % 7 == 0) ? 0.02 : 0.0002 * i; }
}
static void fill_joints(void *m, size_t n)
{
	sensor_msgs__msg__JointState *j = m; size_t i; char name[32];
	header(&j->header, "base_link");
	rosidl_runtime_c__String__Sequence__init(&j->name, n);
	rosidl_runtime_c__double__Sequence__init(&j->position, n);
	rosidl_runtime_c__double__Sequence__init(&j->velocity, n);
	rosidl_runtime_c__double__Sequence__init(&j->effort, n);
	for(i = 0; i < n; i++)
	{
		snprintf(name, sizeof name, "arm_joint_%zu", i); rosidl_runtime_c__String__assign(&j->name.data[i], name);
		j->position.data[i] = 0.01 * i; j->velocity.data[i] = -0.001 * i; j->effort.data[i] = 1.0 + i;
	}
}
static void fill_tf(void *m, size_t n)
{
	tf2_msgs__msg__TFMessage *t = m; size_t i; char name[32];
	geometry_msgs__msg__TransformStamped__Sequence__init(&t->transforms, n);
	for(i = 0; i < n; i++)
	{
		geometry_msgs__msg__TransformStamped *x = &t->transforms.data[i];
		header(&x->header, i ? "base_link" : "odom");
		snprintf(name, sizeof name, "link_%zu", i); rosidl_runtime_c__String__assign(&x->child_frame_id, name);
		x->transform.translation.x = 0.1 * i; x->transform.translation.y = 0.2; x->transform.translation.z = -0.05 * i;
		x->transform.rotation.z = sin(i * 0.1); x->transform.rotation.w = cos(i * 0.1);
	}
}
static void fill_scan(void *m, size_t n)
{
	sensor_msgs__msg__LaserScan *s = m; size_t i;
	header(&s->header, "laser");
	s->angle_min = -3.14159f; s->angle_max = 3.14159f; s->angle_increment = 6.28318f / n;
	s->time_increment = 1e-5f; s->scan_time = 0.1f; s->range_min = 0.1f; s->range_max = 30.0f;
	rosidl_runtime_c__float__Sequence__init(&s->ranges, n);
	rosidl_runtime_c__float__Sequence__init(&s->intensities, n);
	for(i = 0; i < n; i++) { s->ranges.data[i] = 1.0f + (float)(i % 1000) * 0.01f; s->intensities.data[i] = (float)(i % 255); }
}
static void fill_grid(void *m, size_t n)
{
	nav_msgs__msg__OccupancyGrid *g = m; size_t i, side = (size_t)sqrt((double)n);
	header(&g->header, "map");
	g->info.map_load_time.sec = 1700000000; g->info.resolution = 0.05f; g->info.width = (uint32_t)side; g->info.height = (uint32_t)(n / side);
	pose(&g->info.origin, 0.0);
	rosidl_runtime_c__int8__Sequence__init(&g->data, n);
	for(i = 0; i < n; i++) g->data.data[i] = (int8_t)((i / 7) % 3 == 0 ? 100 : (i % 11 == 0 ? -1 : 0));
}
static void fill_cloud(void *m, size_t n)
{
	sensor_msgs__msg__PointCloud2 *c = m; size_t i; const char *names[4] = {"x", "y", "z", "intensity"}; float *f;
	header(&c->header, "lidar");
	c->height = 1; c->width = (uint32_t)n; c->is_bigendian = false; c->point_step = 16; c->row_step = (uint32_t)(16 * n); c->is_dense = true;
	sensor_msgs__msg__PointField__Sequence__init(&c->fields, 4);
	for(i = 0; i < 4; i++) { rosidl_runtime_c__String__assign(&c->fields.data[i].name, names[i]); c->fields.data[i].offset = (uint32_t)(4 * i); c->fields.data[i].datatype = 7; c->fields.data[i].count = 1; }
	rosidl_runtime_c__uint8__Sequence__init(&c->data, 16 * n);
	f = (float *)c->data.data;
	for(i = 0; i < n; i++) { f[4 * i] = (float)i * 0.01f; f[4 * i + 1] = 1.0f; f[4 * i + 2] = -0.5f; f[4 * i + 3] = (float)(i % 100); }
}
static void image_dims(size_t n, size_t *w, size_t *h) { *w = n == 19200 ? 160 : n == 307200 ? 640 : n == 2073600 ? 1920 : 3840; *h = n / *w; }
static const char *image_label(size_t n) { static char b[32]; size_t w, h; image_dims(n, &w, &h); snprintf(b, sizeof b, "%zux%zu", w, h); return b; }
static void fill_image(void *m, size_t n)
{
	sensor_msgs__msg__Image *im = m; size_t i, w, h;
	image_dims(n, &w, &h);
	header(&im->header, "camera_optical");
	im->height = (uint32_t)h; im->width = (uint32_t)w; rosidl_runtime_c__String__assign(&im->encoding, "rgb8"); im->is_bigendian = 0; im->step = (uint32_t)(3 * w);
	rosidl_runtime_c__uint8__Sequence__init(&im->data, 3 * n);
	for(i = 0; i < 3 * n; i++) im->data.data[i] = (uint8_t)(i * 31 + 7);
}
static void fill_markers(void *m, size_t n)
{
	visualization_msgs__msg__MarkerArray *a = m; size_t i, k; char text[32];
	visualization_msgs__msg__Marker__Sequence__init(&a->markers, n);
	for(i = 0; i < n; i++)
	{
		visualization_msgs__msg__Marker *mk = &a->markers.data[i];
		header(&mk->header, "map"); rosidl_runtime_c__String__assign(&mk->ns, "trajectories");
		mk->id = (int32_t)i; mk->type = 4; mk->action = 0; pose(&mk->pose, i * 0.01);
		mk->scale.x = 0.05; mk->color.r = 1.0f; mk->color.a = 0.8f; mk->lifetime.sec = 1; mk->frame_locked = true;
		geometry_msgs__msg__Point__Sequence__init(&mk->points, 10);
		std_msgs__msg__ColorRGBA__Sequence__init(&mk->colors, 10);
		for(k = 0; k < 10; k++) { mk->points.data[k].x = (double)k; mk->points.data[k].y = (double)i; mk->colors.data[k].g = (float)k / 10.0f; mk->colors.data[k].a = 1.0f; }
		snprintf(text, sizeof text, "marker_%zu", i); rosidl_runtime_c__String__assign(&mk->text, text);
	}
}

const CatalogEntry catalog[] = {
	{"std_msgs/String", "chars", TS(std_msgs, String), fill_string, {16, 256, 4096, 65536, 1048576}, 5, NULL},
	{"geometry_msgs/PoseStamped", "", TS(geometry_msgs, PoseStamped), fill_pose, {1}, 1, NULL},
	{"sensor_msgs/Imu", "", TS(sensor_msgs, Imu), fill_imu, {1}, 1, NULL},
	{"nav_msgs/Odometry", "", TS(nav_msgs, Odometry), fill_odom, {1}, 1, NULL},
	{"sensor_msgs/JointState", "joints", TS(sensor_msgs, JointState), fill_joints, {6, 30, 100, 1000}, 4, NULL},
	{"tf2_msgs/TFMessage", "transforms", TS(tf2_msgs, TFMessage), fill_tf, {1, 10, 100, 1000}, 4, NULL},
	{"visualization_msgs/MarkerArray", "markers", TS(visualization_msgs, MarkerArray), fill_markers, {1, 10, 100, 1000}, 4, NULL},
	{"sensor_msgs/LaserScan", "points", TS(sensor_msgs, LaserScan), fill_scan, {360, 1440, 10000, 100000}, 4, NULL},
	{"nav_msgs/OccupancyGrid", "cells", TS(nav_msgs, OccupancyGrid), fill_grid, {10000, 250000, 4000000}, 3, NULL},
	{"sensor_msgs/PointCloud2", "points", TS(sensor_msgs, PointCloud2), fill_cloud, {1000, 10000, 100000, 1000000}, 4, NULL},
	{"sensor_msgs/Image", "pixels", TS(sensor_msgs, Image), fill_image, {19200, 307200, 2073600, 8294400}, 4, image_label},
};
const int catalog_count = sizeof catalog / sizeof catalog[0];

const CatalogEntry *catalog_find(const char *name)
{
	int i;
	for(i = 0; i < catalog_count; i++)
	{
		const char *s = strchr(catalog[i].name, '/');
		if(!strcmp(catalog[i].name, name) || (s && !strcmp(s + 1, name))) return &catalog[i];
	}
	return NULL;
}
