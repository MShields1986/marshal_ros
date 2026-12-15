#define _GNU_SOURCE /* strnlen */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <rosidl_typesupport_introspection_c/message_introspection.h>
#include <rosidl_typesupport_introspection_c/field_types.h>
#include <rosidl_runtime_c/string.h>
#include "marshal.h"
#include "rosmarshal.h"

typedef rosidl_typesupport_introspection_c__MessageMembers MM;
typedef rosidl_typesupport_introspection_c__MessageMember MB;
typedef struct { void *data; size_t size, capacity; } GenericSeq; /* layout of all rosidl C sequences */

#define MARSHAL_INLINE_MAX 256 /* maximum number of bytes in one in-line Marshal struct member */
static const MM *mm(const rosidl_message_type_support_t *ts) { return (const MM *)ts->data; }

/* ---------- schema generation ---------- */
typedef struct { char *text; size_t len, cap; char *done[256]; int done_count; int failed; } Out;
static void out(Out *o, const char *fmt, ...)
{
	va_list a; int n;
	for(;;)
	{
		va_start(a, fmt); n = vsnprintf(o->text + o->len, o->cap - o->len, fmt, a); va_end(a);
		if((size_t)n < o->cap - o->len) { o->len += (size_t)n; return; }
		o->cap = o->cap * 2 + (size_t)n; o->text = realloc(o->text, o->cap);
	}
}
static const char *mtype(uint8_t t)
{
	switch(t)
	{
		case rosidl_typesupport_introspection_c__ROS_TYPE_FLOAT: return "float";
		case rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE: return "double";
		case rosidl_typesupport_introspection_c__ROS_TYPE_CHAR: return "int8";
		case rosidl_typesupport_introspection_c__ROS_TYPE_BOOLEAN: return "bool";
		case rosidl_typesupport_introspection_c__ROS_TYPE_OCTET: return "uint8";
		case rosidl_typesupport_introspection_c__ROS_TYPE_UINT8: return "uint8";
		case rosidl_typesupport_introspection_c__ROS_TYPE_INT8: return "int8";
		case rosidl_typesupport_introspection_c__ROS_TYPE_UINT16: return "uint16";
		case rosidl_typesupport_introspection_c__ROS_TYPE_INT16: return "int16";
		case rosidl_typesupport_introspection_c__ROS_TYPE_UINT32: return "uint32";
		case rosidl_typesupport_introspection_c__ROS_TYPE_INT32: return "int32";
		case rosidl_typesupport_introspection_c__ROS_TYPE_UINT64: return "uint64";
		case rosidl_typesupport_introspection_c__ROS_TYPE_INT64: return "int64";
	}
	return NULL;
}
static size_t esize(uint8_t t)
{
	switch(t)
	{
		case rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE: case rosidl_typesupport_introspection_c__ROS_TYPE_UINT64: case rosidl_typesupport_introspection_c__ROS_TYPE_INT64: return 8;
		case rosidl_typesupport_introspection_c__ROS_TYPE_FLOAT: case rosidl_typesupport_introspection_c__ROS_TYPE_UINT32: case rosidl_typesupport_introspection_c__ROS_TYPE_INT32: return 4;
		case rosidl_typesupport_introspection_c__ROS_TYPE_UINT16: case rosidl_typesupport_introspection_c__ROS_TYPE_INT16: return 2;
		default: return 1;
	}
}
static int is_seq(const MB *m) { return m->is_array_ && (m->array_size_ == 0 || m->is_upper_bound_); }
static void struct_name(char *buf, size_t n, const MM *t) { snprintf(buf, n, "%s__%s", t->message_namespace_, t->message_name_); }

static void emit_struct(Out *o, const MM *t, int is_root)
{
	char name[160], sub[160]; uint32_t i; int k;
	struct_name(name, sizeof name, t);
	if(!is_root)
	{
		for(k = 0; k < o->done_count; k++) if(!strcmp(o->done[k], name)) return;
		if(o->done_count < 256) o->done[o->done_count++] = strdup(name);
	}
	/* dependencies first */
	for(i = 0; i < t->member_count_; i++)
	{
		const MB *m = &t->members_[i];
		if(m->type_id_ == rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE) emit_struct(o, mm(m->members_), 0);
		if(m->type_id_ == rosidl_typesupport_introspection_c__ROS_TYPE_STRING && m->is_array_)
		{
			for(k = 0; k < o->done_count && strcmp(o->done[k], "rosidl_runtime_c__String"); k++);
			if(k == o->done_count)
			{
				o->done[o->done_count++] = strdup("rosidl_runtime_c__String");
				out(o, "struct{\n\tchar *[size + 1]data;\n\tuint64 size;\n\tuint64 capacity;\n}rosidl_runtime_c__String;\n");
			}
		}
	}
	out(o, "struct{\n");
	for(i = 0; i < t->member_count_; i++)
	{
		const MB *m = &t->members_[i]; const char *n = m->name_, *pt = mtype(m->type_id_);
		if(m->type_id_ == rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE) { struct_name(sub, sizeof sub, mm(m->members_)); pt = sub; }
		else if(m->type_id_ == rosidl_typesupport_introspection_c__ROS_TYPE_STRING) pt = m->is_array_ ? "rosidl_runtime_c__String" : NULL;
		else if(pt == NULL) { o->failed = 1; return; } /* long double / wchar / wstring */
		if(!m->is_array_)
		{
			if(m->type_id_ == rosidl_typesupport_introspection_c__ROS_TYPE_STRING) /* The {data,size,capacity} members of a rosidl String become members of the parent. The Marshal text length includes the NUL. */
				out(o, "\tchar *[%s_size + 1]%s;\n\tuint64 %s_size;\n\tuint64 %s_capacity;\n", n, n, n, n);
			else
				out(o, "\t%s %s;\n", pt, n);
		} else if(!is_seq(m))
		{
			size_t per = MARSHAL_INLINE_MAX / esize(m->type_id_), left = m->array_size_, part = 0;
			if(m->type_id_ == rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE || m->type_id_ == rosidl_typesupport_introspection_c__ROS_TYPE_STRING)
				per = left; /* Marshal keeps struct arrays in a different allocation, thus the in-line limit does not apply */
			/* A Marshal struct member contains a maximum of 256 in-line bytes. Divide a larger array (for example,
			   double covariance[36]) into consecutive parts that have the same C layout. */
			for(; left > 0; part++, left -= left < per ? left : per)
				if(part == 0) out(o, "\t%s %s[%zu];\n", pt, n, left < per ? left : per);
				else out(o, "\t%s %s__%zu[%zu];\n", pt, n, part, left < per ? left : per);
		}
		else /* the {data,size,capacity} members of a rosidl sequence become members of the parent */
			out(o, "\t%s *[%s_size]%s;\n\tuint64 %s_size;\n\tuint64 %s_capacity;\n", pt, n, n, n, n);
	}
	out(o, "}%s;\n", is_root ? "root" : name);
}

char *rosmarshal_schema(const rosidl_message_type_support_t *ts)
{
	Out o; int k;
	memset(&o, 0, sizeof o); o.cap = 4096; o.text = malloc(o.cap); o.text[0] = 0;
	emit_struct(&o, mm(ts), 1);
	for(k = 0; k < o.done_count; k++) free(o.done[k]);
	if(o.failed) { free(o.text); return NULL; }
	return o.text;
}

/* ---------- checksum calculation ---------- */
static uint64_t mix(uint64_t h, uint64_t v) { return (h ^ v) * 0x100000001B3ull + 0x9E3779B97F4A7C15ull; }
static uint64_t sum_bytes(const void *data, size_t n)
{
	const uint8_t *p = data; uint64_t s = n, w, s2 = 0; size_t i = 0;
	for(; i + 16 <= n; i += 16) { memcpy(&w, p + i, 8); s += w; memcpy(&w, p + i + 8, 8); s2 += w; }
	for(; i + 8 <= n; i += 8) { memcpy(&w, p + i, 8); s += w; }
	w = 0; memcpy(&w, p + i, n - i);
	return s + s2 + w;
}
static uint64_t cs_str(uint64_t h, const char *s, size_t n) { return mix(h, sum_bytes(s ? s : "", s ? n : 0)); }

static uint64_t walk_c(const MM *t, const uint8_t *msg, uint64_t h)
{
	uint32_t i; size_t k;
	for(i = 0; i < t->member_count_; i++)
	{
		const MB *m = &t->members_[i]; const uint8_t *p = msg + m->offset_;
		int str = m->type_id_ == rosidl_typesupport_introspection_c__ROS_TYPE_STRING, sub = m->type_id_ == rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE;
		const MM *nt = sub ? mm(m->members_) : NULL;
		if(!m->is_array_)
		{
			if(str) { const rosidl_runtime_c__String *s = (const void *)p; h = cs_str(h, s->data, s->size); }
			else if(sub) h = walk_c(nt, p, h);
			else h = mix(h, sum_bytes(p, esize(m->type_id_)));
		} else
		{
			const uint8_t *base = p; size_t count = m->array_size_;
			if(is_seq(m)) { const GenericSeq *s = (const void *)p; base = s->data; count = s->size; h = mix(h, count); }
			if(str) for(k = 0; k < count; k++) { const rosidl_runtime_c__String *s = (const void *)(base + k * sizeof(rosidl_runtime_c__String)); h = cs_str(h, s->data, s->size); }
			else if(sub) for(k = 0; k < count; k++) h = walk_c(nt, base + k * nt->size_of_, h);
			else h = mix(h, count ? sum_bytes(base, count * esize(m->type_id_)) : 0);
		}
	}
	return h;
}
uint64_t rosmarshal_checksum_c(const rosidl_message_type_support_t *ts, const void *msg) { return walk_c(mm(ts), msg, 0); }

/* read one number member from the buffer, as little-endian bytes */
static void get_scalar(MarshalHandleHeader *h, MarshalAllocationID a, uint32 idx, char *n, uint8_t t, uint8_t out8[8])
{
	switch(t)
	{
		case rosidl_typesupport_introspection_c__ROS_TYPE_FLOAT: { float v = marshal_real32_index_get(h, a, idx, n, 0, NULL); memcpy(out8, &v, 4); } break;
		case rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE: { double v = marshal_real64_index_get(h, a, idx, n, 0, NULL); memcpy(out8, &v, 8); } break;
		case rosidl_typesupport_introspection_c__ROS_TYPE_BOOLEAN: out8[0] = (uint8_t)marshal_boolean_index_get(h, a, idx, n, 0, NULL); break;
		case rosidl_typesupport_introspection_c__ROS_TYPE_OCTET: case rosidl_typesupport_introspection_c__ROS_TYPE_UINT8: out8[0] = marshal_uint8_index_get(h, a, idx, n, 0, NULL); break;
		case rosidl_typesupport_introspection_c__ROS_TYPE_CHAR: case rosidl_typesupport_introspection_c__ROS_TYPE_INT8: { int8 v = marshal_int8_index_get(h, a, idx, n, 0, NULL); memcpy(out8, &v, 1); } break;
		case rosidl_typesupport_introspection_c__ROS_TYPE_UINT16: { uint16 v = marshal_uint16_index_get(h, a, idx, n, 0, NULL); memcpy(out8, &v, 2); } break;
		case rosidl_typesupport_introspection_c__ROS_TYPE_INT16: { int16 v = marshal_int16_index_get(h, a, idx, n, 0, NULL); memcpy(out8, &v, 2); } break;
		case rosidl_typesupport_introspection_c__ROS_TYPE_UINT32: { uint32 v = marshal_uint32_index_get(h, a, idx, n, 0, NULL); memcpy(out8, &v, 4); } break;
		case rosidl_typesupport_introspection_c__ROS_TYPE_INT32: { int32 v = marshal_int32_index_get(h, a, idx, n, 0, NULL); memcpy(out8, &v, 4); } break;
		case rosidl_typesupport_introspection_c__ROS_TYPE_UINT64: { uint64 v = marshal_uint64_index_get(h, a, idx, n, 0, NULL); memcpy(out8, &v, 8); } break;
		case rosidl_typesupport_introspection_c__ROS_TYPE_INT64: { int64 v = marshal_int64_index_get(h, a, idx, n, 0, NULL); memcpy(out8, &v, 8); } break;
	}
}
static void get_vector(MarshalHandleHeader *h, MarshalAllocationID a, uint32 idx, char *n, uint8_t t, void *v, uint len)
{
	switch(t)
	{
		case rosidl_typesupport_introspection_c__ROS_TYPE_FLOAT: marshal_real32_index_vector_get(h, a, idx, n, v, len); break;
		case rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE: marshal_real64_index_vector_get(h, a, idx, n, v, len); break;
		case rosidl_typesupport_introspection_c__ROS_TYPE_BOOLEAN: marshal_boolean_index_vector_get(h, a, idx, n, v, len); break;
		case rosidl_typesupport_introspection_c__ROS_TYPE_OCTET: case rosidl_typesupport_introspection_c__ROS_TYPE_UINT8: marshal_uint8_index_vector_get(h, a, idx, n, v, len); break;
		case rosidl_typesupport_introspection_c__ROS_TYPE_CHAR: case rosidl_typesupport_introspection_c__ROS_TYPE_INT8: marshal_int8_index_vector_get(h, a, idx, n, v, len); break;
		case rosidl_typesupport_introspection_c__ROS_TYPE_UINT16: marshal_uint16_index_vector_get(h, a, idx, n, v, len); break;
		case rosidl_typesupport_introspection_c__ROS_TYPE_INT16: marshal_int16_index_vector_get(h, a, idx, n, v, len); break;
		case rosidl_typesupport_introspection_c__ROS_TYPE_UINT32: marshal_uint32_index_vector_get(h, a, idx, n, v, len); break;
		case rosidl_typesupport_introspection_c__ROS_TYPE_INT32: marshal_int32_index_vector_get(h, a, idx, n, v, len); break;
		case rosidl_typesupport_introspection_c__ROS_TYPE_UINT64: marshal_uint64_index_vector_get(h, a, idx, n, v, len); break;
		case rosidl_typesupport_introspection_c__ROS_TYPE_INT64: marshal_int64_index_vector_get(h, a, idx, n, v, len); break;
	}
}
/* number of elements in a struct array allocation */
static size_t struct_count(MarshalHandleHeader *h, MarshalAllocationID a)
{
	size_t content = 0, size_of = 0; MarshalTypeID type; uint32 dims[MARSHAL_LIMIT_ALLOCATION_DIMENSIONS_FOLD_MAX]; uint folds;
	if(a == 0 || marshal_allocation_get(h, a, &content, &type, dims, &folds) == NULL) return 0;
	if(!marshal_struct_get(h, type, NULL, NULL, NULL, &size_of, NULL, NULL) || size_of == 0) return 0;
	return content / size_of;
}
static uint64_t walk_m(MarshalHandleHeader *h, const MM *t, MarshalAllocationID a, uint32 idx, uint64_t hs)
{
	uint32_t i; size_t k; uint8_t tmp[8];
	for(i = 0; i < t->member_count_; i++)
	{
		const MB *m = &t->members_[i]; char *n = (char *)m->name_;
		int str = m->type_id_ == rosidl_typesupport_introspection_c__ROS_TYPE_STRING, sub = m->type_id_ == rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE;
		const MM *nt = sub ? mm(m->members_) : NULL;
		if(!m->is_array_)
		{
			if(str) { char *s = marshal_text_index_get(h, a, idx, n, NULL, NULL); hs = cs_str(hs, s, s ? strlen(s) : 0); }
			else if(sub) hs = walk_m(h, nt, marshal_pointer_index_get(h, a, idx, n, NULL), 0, hs);
			else { memset(tmp, 0, 8); get_scalar(h, a, idx, n, m->type_id_, tmp); hs = mix(hs, sum_bytes(tmp, esize(m->type_id_))); }
		} else if(!is_seq(m))
		{
			if(str || sub)
			{
				MarshalAllocationID e = marshal_pointer_index_get(h, a, idx, n, NULL);
				for(k = 0; k < m->array_size_; k++)
					if(str) { char *s = marshal_text_index_get(h, e, (uint32)k, "data", NULL, NULL); hs = cs_str(hs, s, s ? strlen(s) : 0); }
					else hs = walk_m(h, nt, e, (uint32)k, hs);
			} else
			{
				size_t bytes = m->array_size_ * esize(m->type_id_), per = MARSHAL_INLINE_MAX / esize(m->type_id_), done, part;
				uint8_t stackbuf[512], *v = bytes <= sizeof stackbuf ? stackbuf : malloc(bytes); char chunk[160];
				for(done = part = 0; done < m->array_size_; part++, done += per)
				{
					size_t cnt = m->array_size_ - done < per ? m->array_size_ - done : per;
					if(part) snprintf(chunk, sizeof chunk, "%s__%zu", n, part);
					get_vector(h, a, idx, part ? chunk : n, m->type_id_, v + done * esize(m->type_id_), (uint)cnt);
				}
				hs = mix(hs, sum_bytes(v, bytes));
				if(v != stackbuf) free(v);
			}
		} else
		{
			MarshalAllocationID e = marshal_pointer_index_get(h, a, idx, n, NULL);
			if(str || sub)
			{
				size_t count = struct_count(h, e);
				hs = mix(hs, count);
				for(k = 0; k < count; k++)
					if(str) { char *s = marshal_text_index_get(h, e, (uint32)k, "data", NULL, NULL); hs = cs_str(hs, s, s ? strlen(s) : 0); }
					else hs = walk_m(h, nt, e, (uint32)k, hs);
			} else
			{	/* sequence of numbers: read the packed array from the buffer */
				size_t content = 0; MarshalTypeID type; uint32 dims[MARSHAL_LIMIT_ALLOCATION_DIMENSIONS_FOLD_MAX]; uint folds;
				uint8 *p = e ? marshal_allocation_get(h, e, &content, &type, dims, &folds) : NULL;
				if(p == NULL) content = 0;
				hs = mix(hs, content / esize(m->type_id_));
				hs = mix(hs, content ? sum_bytes(p, content) : 0);
			}
		}
	}
	return hs;
}
uint64_t rosmarshal_checksum_marshal(const rosidl_message_type_support_t *ts, MarshalHandleHeader *h)
{
	return walk_m(h, mm(ts), MARSHAL_ALLOCATION_ROOT_ID, 0, 0);
}

size_t rosmarshal_msg_size(const rosidl_message_type_support_t *ts) { return mm(ts)->size_of_; }
void *rosmarshal_msg_create(const rosidl_message_type_support_t *ts)
{
	void *m = calloc(1, mm(ts)->size_of_);
	mm(ts)->init_function(m, ROSIDL_RUNTIME_C_MSG_INIT_ALL);
	return m;
}
void rosmarshal_msg_fini_keep(const rosidl_message_type_support_t *ts, void *msg) { mm(ts)->fini_function(msg); memset(msg, 0, mm(ts)->size_of_); }
void rosmarshal_msg_destroy(const rosidl_message_type_support_t *ts, void *msg) { mm(ts)->fini_function(msg); free(msg); }

/* ---------- in-place reader with calculated offsets ----------
   Generated access functions can use this method. Marshal packs the struct content in the sequence of the
   schema, with no pads. A number uses its own size. A nested struct or a pointer uses a 4-byte allocation ID.
   Thus the code calculates the member offsets one time for each type. It uses the same introspection data as
   the schema. It then reads the fields directly from the buffer. Marshal finds only the allocation IDs. The
   code makes sure that each allocation is sufficiently large before it reads the data. */
#define M_ID_SIZE 4
#define M_SEQ_SIZE (M_ID_SIZE + 2 * sizeof(uint64_t)) /* {T *[n_size]n; uint64 n_size; uint64 n_capacity;} */
typedef struct { const MM *t; size_t size; size_t *off; } FastStruct;
static FastStruct fast_cache[128]; static int fast_count = 0;

static size_t fast_member_size(const MB *m)
{
	int str = m->type_id_ == rosidl_typesupport_introspection_c__ROS_TYPE_STRING, sub = m->type_id_ == rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE;
	if(!m->is_array_) return str ? M_SEQ_SIZE : sub ? M_ID_SIZE : esize(m->type_id_);
	if(is_seq(m)) return M_SEQ_SIZE;
	return (str || sub) ? M_ID_SIZE : m->array_size_ * esize(m->type_id_);
}
static FastStruct *fast_get(const MM *t)
{
	int k; uint32_t i; FastStruct *f;
	for(k = 0; k < fast_count; k++) if(fast_cache[k].t == t) return &fast_cache[k];
	if(fast_count == 128) return NULL;
	f = &fast_cache[fast_count++];
	f->t = t; f->off = malloc(sizeof(size_t) * (t->member_count_ + 1)); f->size = 0;
	for(i = 0; i < t->member_count_; i++) { f->off[i] = f->size; f->size += fast_member_size(&t->members_[i]); }
	return f;
}
static const uint8_t *fast_alloc(MarshalHandleHeader *h, const uint8_t *id_at, size_t *content)
{
	uint32_t id; const uint8_t *d;
	memcpy(&id, id_at, sizeof id);
	*content = 0;
	if(id == 0) return NULL;
	d = marshal_allocation_get(h, id, content, NULL, NULL, NULL);
	if(d == NULL) *content = 0;
	return d;
}
static uint64_t fast_text(MarshalHandleHeader *h, const uint8_t *id_at, uint64_t hs)
{
	size_t cs; const char *s = (const char *)fast_alloc(h, id_at, &cs);
	return cs_str(hs, s, s ? strnlen(s, cs) : 0);
}
static uint64_t walk_f(MarshalHandleHeader *h, const MM *t, const uint8_t *p, uint64_t hs, int *ok)
{
	FastStruct *f = fast_get(t); uint32_t i; size_t k, cs, count;
	if(!f) { *ok = 0; return hs; }
	for(i = 0; i < t->member_count_ && *ok; i++)
	{
		const MB *m = &t->members_[i]; const uint8_t *q = p + f->off[i], *d;
		int str = m->type_id_ == rosidl_typesupport_introspection_c__ROS_TYPE_STRING, sub = m->type_id_ == rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE;
		const MM *nt = sub ? mm(m->members_) : NULL; FastStruct *nf = sub ? fast_get(nt) : NULL;
		if(sub && !nf) { *ok = 0; break; }
		if(!m->is_array_)
		{
			if(str) hs = fast_text(h, q, hs);
			else if(sub) { d = fast_alloc(h, q, &cs); if(!d || cs < nf->size) { *ok = 0; break; } hs = walk_f(h, nt, d, hs, ok); }
			else hs = mix(hs, sum_bytes(q, esize(m->type_id_)));
		} else if(!is_seq(m))
		{
			if(str || sub)
			{
				size_t es = str ? M_SEQ_SIZE : nf->size;
				d = fast_alloc(h, q, &cs);
				if(!d || cs < m->array_size_ * es) { *ok = 0; break; }
				for(k = 0; k < m->array_size_ && *ok; k++)
					hs = str ? fast_text(h, d + k * es, hs) : walk_f(h, nt, d + k * es, hs, ok);
			} else
				hs = mix(hs, sum_bytes(q, m->array_size_ * esize(m->type_id_)));
		} else
		{
			d = fast_alloc(h, q, &cs);
			if(str || sub)
			{
				size_t es = str ? M_SEQ_SIZE : nf->size;
				count = cs / es; hs = mix(hs, count);
				for(k = 0; k < count && *ok; k++)
					hs = str ? fast_text(h, d + k * es, hs) : walk_f(h, nt, d + k * es, hs, ok);
			} else
			{
				hs = mix(hs, cs / esize(m->type_id_));
				hs = mix(hs, cs ? sum_bytes(d, cs) : 0);
			}
		}
	}
	return hs;
}
uint64_t rosmarshal_checksum_marshal_direct(const rosidl_message_type_support_t *ts, MarshalHandleHeader *h)
{
	size_t cs = 0; int ok = 1; uint64_t hs; FastStruct *f = fast_get(mm(ts));
	const uint8_t *root = marshal_allocation_get(h, MARSHAL_ALLOCATION_ROOT_ID, &cs, NULL, NULL, NULL);
	if(!f || !root || cs != f->size) return 0xBAD0BAD0BAD0BAD0ull; /* the layout is not the same as the generated schema */
	hs = walk_f(h, mm(ts), root, 0, &ok);
	return ok ? hs : 0xBAD1BAD1BAD1BAD1ull;
}
