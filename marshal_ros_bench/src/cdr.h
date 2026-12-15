/* Small XCDR1 little-endian codec for the three ROS 2 messages. The bytes have the same layout as the
   output of Fast-CDR and rosidl. A 4-byte encapsulation header is at the start. The alignment is relative
   to the end of this header. The deserialize functions do the same work as the rosidl C typesupport. They
   use malloc and memcpy for strings and sequences. */
#ifndef CDR_H
#define CDR_H
#include <stdlib.h>
#include <string.h>
#include <marshal_msg_schemas/ros_msgs.h>

typedef struct { uint8_t *base, *p; } CdrW;
typedef struct { const uint8_t *base, *p, *end; int err; } CdrR;

#define CDR_ALIGN(c, n) do { size_t o_ = (size_t)((c)->p - (c)->base); (c)->p += (-(o_)) & ((n) - 1); } while(0)

/* ---------- size ---------- */
static size_t cdr_al(size_t o, size_t n) { return (o + n - 1) & ~(n - 1); }
static size_t cdr_size_str(size_t o, size_t len) { return cdr_al(o, 4) + 4 + len + 1; }
static size_t cdr_size_header(size_t o, const std_msgs_Header *h) { o = cdr_al(o, 4) + 8; return cdr_size_str(o, h->frame_id.size); }
static size_t cdr_size_pose(const geometry_msgs_PoseStamped *m) { size_t o = cdr_size_header(0, &m->header); return 4 + cdr_al(o, 8) + 7 * 8; }
static size_t cdr_size_image(const sensor_msgs_Image *m)
{
	size_t o = cdr_size_header(0, &m->header);
	o = cdr_al(o, 4) + 8; o = cdr_size_str(o, m->encoding.size); o += 1; o = cdr_al(o, 4) + 4;
	o = cdr_al(o, 4) + 4 + m->data.size; return 4 + o;
}
static size_t cdr_size_cloud(const sensor_msgs_PointCloud2 *m)
{
	size_t o = cdr_size_header(0, &m->header), i;
	o = cdr_al(o, 4) + 8 + 4;
	for(i = 0; i < m->fields.size; i++) { o = cdr_size_str(o, m->fields.data[i].name.size); o = cdr_al(o, 4) + 4; o += 1; o = cdr_al(o, 4) + 4; }
	o += 1; o = cdr_al(o, 4) + 8; o = cdr_al(o, 4) + 4 + m->data.size; o += 1; return 4 + o;
}

/* ---------- write ---------- */
static void cw_u8(CdrW *c, uint8_t v) { *c->p++ = v; }
static void cw_u32(CdrW *c, uint32_t v) { CDR_ALIGN(c, 4); memcpy(c->p, &v, 4); c->p += 4; }
static void cw_f64(CdrW *c, double v) { CDR_ALIGN(c, 8); memcpy(c->p, &v, 8); c->p += 8; }
static void cw_str(CdrW *c, const rosidl_String *s) { cw_u32(c, (uint32_t)s->size + 1); memcpy(c->p, s->data, s->size); c->p[s->size] = 0; c->p += s->size + 1; }
static void cw_bytes(CdrW *c, const rosidl_U8Seq *s) { cw_u32(c, (uint32_t)s->size); memcpy(c->p, s->data, s->size); c->p += s->size; }
static void cw_header(CdrW *c, const std_msgs_Header *h) { cw_u32(c, (uint32_t)h->stamp.sec); cw_u32(c, h->stamp.nanosec); cw_str(c, &h->frame_id); }
static uint8_t *cw_begin(CdrW *c, uint8_t *buf) { buf[0] = 0; buf[1] = 1; buf[2] = 0; buf[3] = 0; c->base = buf + 4; c->p = c->base; return buf; }

static size_t cdr_write_pose(uint8_t *buf, const geometry_msgs_PoseStamped *m)
{ CdrW c; cw_begin(&c, buf); cw_header(&c, &m->header);
  cw_f64(&c, m->pose.position.x); cw_f64(&c, m->pose.position.y); cw_f64(&c, m->pose.position.z);
  cw_f64(&c, m->pose.orientation.x); cw_f64(&c, m->pose.orientation.y); cw_f64(&c, m->pose.orientation.z); cw_f64(&c, m->pose.orientation.w);
  return (size_t)(c.p - buf); }
static size_t cdr_write_image(uint8_t *buf, const sensor_msgs_Image *m)
{ CdrW c; cw_begin(&c, buf); cw_header(&c, &m->header); cw_u32(&c, m->height); cw_u32(&c, m->width); cw_str(&c, &m->encoding);
  cw_u8(&c, m->is_bigendian); cw_u32(&c, m->step); cw_bytes(&c, &m->data); return (size_t)(c.p - buf); }
static size_t cdr_write_cloud(uint8_t *buf, const sensor_msgs_PointCloud2 *m)
{ CdrW c; size_t i; cw_begin(&c, buf); cw_header(&c, &m->header); cw_u32(&c, m->height); cw_u32(&c, m->width);
  cw_u32(&c, (uint32_t)m->fields.size);
  for(i = 0; i < m->fields.size; i++) { cw_str(&c, &m->fields.data[i].name); cw_u32(&c, m->fields.data[i].offset); cw_u8(&c, m->fields.data[i].datatype); cw_u32(&c, m->fields.data[i].count); }
  cw_u8(&c, m->is_bigendian); cw_u32(&c, m->point_step); cw_u32(&c, m->row_step); cw_bytes(&c, &m->data); cw_u8(&c, m->is_dense);
  return (size_t)(c.p - buf); }

/* ---------- read (allocates memory, the same as the rosidl C typesupport) ---------- */
static uint8_t cr_u8(CdrR *c) { if(c->p + 1 > c->end) { c->err = 1; return 0; } return *c->p++; }
static uint32_t cr_u32(CdrR *c) { uint32_t v; CDR_ALIGN(c, 4); if(c->p + 4 > c->end) { c->err = 1; return 0; } memcpy(&v, c->p, 4); c->p += 4; return v; }
static double cr_f64(CdrR *c) { double v; CDR_ALIGN(c, 8); if(c->p + 8 > c->end) { c->err = 1; return 0; } memcpy(&v, c->p, 8); c->p += 8; return v; }
static void cr_str(CdrR *c, rosidl_String *s)
{ uint32_t n = cr_u32(c); if(c->err || n == 0 || c->p + n > c->end) { c->err = 1; return; }
  s->data = malloc(n); memcpy(s->data, c->p, n); s->size = n - 1; s->capacity = n; c->p += n; }
static void cr_bytes(CdrR *c, rosidl_U8Seq *s)
{ uint32_t n = cr_u32(c); if(c->err || c->p + n > c->end) { c->err = 1; return; }
  s->data = malloc(n ? n : 1); memcpy(s->data, c->p, n); s->size = s->capacity = n; c->p += n; }
static void cr_header(CdrR *c, std_msgs_Header *h) { h->stamp.sec = (int32_t)cr_u32(c); h->stamp.nanosec = cr_u32(c); cr_str(c, &h->frame_id); }
static void cr_begin(CdrR *c, const uint8_t *buf, size_t len) { c->base = buf + 4; c->p = c->base; c->end = buf + len; c->err = len < 4; }

static int cdr_read_pose(const uint8_t *buf, size_t len, geometry_msgs_PoseStamped *m)
{ CdrR c; cr_begin(&c, buf, len); cr_header(&c, &m->header);
  m->pose.position.x = cr_f64(&c); m->pose.position.y = cr_f64(&c); m->pose.position.z = cr_f64(&c);
  m->pose.orientation.x = cr_f64(&c); m->pose.orientation.y = cr_f64(&c); m->pose.orientation.z = cr_f64(&c); m->pose.orientation.w = cr_f64(&c);
  return !c.err; }
static int cdr_read_image(const uint8_t *buf, size_t len, sensor_msgs_Image *m)
{ CdrR c; cr_begin(&c, buf, len); cr_header(&c, &m->header); m->height = cr_u32(&c); m->width = cr_u32(&c); cr_str(&c, &m->encoding);
  m->is_bigendian = cr_u8(&c); m->step = cr_u32(&c); cr_bytes(&c, &m->data); return !c.err; }
static int cdr_read_cloud(const uint8_t *buf, size_t len, sensor_msgs_PointCloud2 *m)
{ CdrR c; uint32_t i, n; cr_begin(&c, buf, len); cr_header(&c, &m->header); m->height = cr_u32(&c); m->width = cr_u32(&c);
  n = cr_u32(&c); if(c.err || n > 1024) return 0;
  m->fields.data = calloc(n ? n : 1, sizeof *m->fields.data); m->fields.size = m->fields.capacity = n;
  for(i = 0; i < n; i++) { cr_str(&c, &m->fields.data[i].name); m->fields.data[i].offset = cr_u32(&c); m->fields.data[i].datatype = cr_u8(&c); m->fields.data[i].count = cr_u32(&c); }
  m->is_bigendian = cr_u8(&c); m->point_step = cr_u32(&c); m->row_step = cr_u32(&c); cr_bytes(&c, &m->data); m->is_dense = cr_u8(&c);
  return !c.err; }

static void ros_free_header(std_msgs_Header *h) { free(h->frame_id.data); }
static void ros_free_image(sensor_msgs_Image *m) { ros_free_header(&m->header); free(m->encoding.data); free(m->data.data); }
static void ros_free_cloud(sensor_msgs_PointCloud2 *m) { size_t i; ros_free_header(&m->header); for(i = 0; i < m->fields.size; i++) free(m->fields.data[i].name.data); free(m->fields.data); free(m->data.data); }
#endif
