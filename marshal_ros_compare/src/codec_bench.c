/* Compare two codecs in one process: CDR (same method as rmw_zenoh) and Marshal. The program uses many ROS 2
   message types and sizes. It does these steps for each type and size:

   Correctness: the program calculates a checksum of each field in the message. The checksum must be the same
   after the CDR round trip, the Marshal in-place read and the Marshal copy.

   Message size: the CDR size, and the Marshal size. The Marshal size includes the schema header, the data and
   the alignment pads.

   Publish time, into a preallocated buffer that simulates SHM:
     CDR            = get_serialized_size + serialize
     Marshal        = in-buffer build (create + transform + next_size + finish)

   Subscribe time. Each path includes the checksum calculation, which reads each field:
     CDR            = deserialize into the same C message each time + checksum
     Marshal copy   = attach (verify) + transform into a C message + checksum + fini
     Marshal inplace= attach (verify) + checksum from fields in the buffer, with the access API (finds fields by name)
     Marshal direct = attach (verify) + checksum from fields in the buffer, at offsets calculated one time for each
                      type. Generated access functions can use this method. Marshal finds only the allocation IDs.
     walk only      = checksum of a C message that is already decoded (the minimum for all paths)

   usage: codec_bench [type-filter] [--csv file] [--min-time seconds] */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "marshal.h"
#include "marshal_inbuffer.h"
#include "rosmarshal.h"
#include "cdr_glue.h"
#include "catalog.h"

static double now_us(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec * 1e6 + t.tv_nsec / 1e3; }
static int cmpd(const void *a, const void *b) { double x = *(const double *)a, y = *(const double *)b; return x < y ? -1 : x > y; }
static double min_time = 0.25e6;

#define MAX_REPS 4000
/* Do the body 5 times or more, for min_time or more. Return the median time in us. */
#define MEASURE(result, ...) do { static double t_[MAX_REPS]; int n_ = 0; double start_ = now_us(); \
	while(n_ < MAX_REPS && (n_ < 5 || now_us() - start_ < min_time)) { double t0_ = now_us(); __VA_ARGS__; t_[n_++] = now_us() - t0_; } \
	qsort(t_, n_, sizeof(double), cmpd); result = t_[n_ / 2]; } while(0)

static volatile uint64_t sink;

int main(int argc, char **argv)
{
	const char *filter = NULL, *csv_path = NULL; FILE *csv = NULL; int e, s, a, failures = 0;
	for(a = 1; a < argc; a++)
	{
		if(!strcmp(argv[a], "--csv") && a + 1 < argc) csv_path = argv[++a];
		else if(!strcmp(argv[a], "--min-time") && a + 1 < argc) min_time = atof(argv[++a]) * 1e6;
		else filter = argv[a];
	}
	setvbuf(stdout, NULL, _IOLBF, 0);
	if(csv_path && !(csv = fopen(csv_path, "w"))) { perror(csv_path); return 2; }
	if(csv) fprintf(csv, "type,size,size_label,cdr_bytes,marshal_bytes,marshal_header_bytes,pub_cdr_us,pub_marshal_us,sub_cdr_us,sub_marshal_copy_us,sub_marshal_inplace_us,sub_marshal_direct_us,attach_verify_us,walk_us,ok\n");
	printf("%-31s %10s %11s %11s | %9s %9s | %9s %9s %9s %9s %9s %9s | %s\n", "type", "size", "CDR bytes", "Marshal B", "pub CDR", "pub Msh", "sub CDR", "copy-out", "in-place", "direct", "attach", "walk", "check");
	for(e = 0; e < catalog_count; e++)
	{
		const CatalogEntry *c = &catalog[e];
		const rosidl_message_type_support_t *its = c->introspection(), *fts = c->fastrtps();
		char *schema_text; MarshalHandleHeader *layout, *schema; void *to_m, *to_c; size_t header_bytes;
		if(filter && !strstr(c->name, filter)) continue;
		schema_text = rosmarshal_schema(its);
		if(!schema_text) { printf("%-31s schema generation not supported\n", c->name); failures++; continue; }
		layout = marshal_parser_from_c_code(schema_text, 0, TRUE);
		schema = marshal_parser_from_c_code(schema_text, 0, FALSE);
		to_m = layout && schema ? marshal_transform_create(layout, schema, TRUE, FALSE) : NULL;
		to_c = layout && schema ? marshal_transform_create(schema, layout, FALSE, TRUE) : NULL;
		if(!to_m || !to_c) { printf("%-31s Marshal could not parse the generated schema\n%s\n", c->name, schema_text); failures++; free(schema_text); continue; }
		header_bytes = marshal_handle_header_size(schema);
		for(s = 0; s < c->size_count; s++)
		{
			size_t n = c->sizes[s], cdr_cap, cdr_len = 0, m_cap, m_size, m_content, used = 0;
			void *msg = rosmarshal_msg_create(its), *cdr_out = rosmarshal_msg_create(its), *m_out = calloc(1, rosmarshal_msg_size(its));
			uint8_t *cdr_buf, *m_buf, *probe; uint64_t cs0, cs_cdr, cs_copy, cs_inplace, cs_direct;
			double pub_cdr, pub_m, sub_cdr, sub_copy, sub_inplace, sub_direct, attach, walk; int ok;
			MarshalHandleHeader st, *h;
			char label[48];
			if(c->size_label) snprintf(label, sizeof label, "%s", c->size_label(n)); else if(*c->size_unit) snprintf(label, sizeof label, "%zu %s", n, c->size_unit); else snprintf(label, sizeof label, "fixed");
			c->fill(msg, n);
			cs0 = rosmarshal_checksum_c(its, msg);
			/* CDR */
			cdr_cap = cdr_estimated_size(fts, msg); cdr_buf = malloc(cdr_cap);
			cdr_len = cdr_serialize(fts, msg, cdr_buf, cdr_cap);
			cs_cdr = cdr_len && cdr_deserialize(fts, cdr_buf, cdr_len, cdr_out) ? rosmarshal_checksum_c(its, cdr_out) : 0;
			/* Marshal: build one time to find the buffer size, then build in a buffer that has exactly that size */
			probe = aligned_alloc(64, ((cdr_cap * 2 + (1 << 20)) + 63) & ~(size_t)63);
			h = marshal_handle_create_in_buffer(&st, schema, probe, cdr_cap * 2 + (1 << 20));
			if(!h || !marshal_transform(to_m, layout, h, msg, NULL)) { printf("%-31s %10s Marshal transform failed\n", c->name, label); failures++; continue; }
			m_size = marshal_handle_in_buffer_next_size(h); marshal_handle_free(h); free(probe);
			m_cap = (m_size + 63) & ~(size_t)63; m_buf = aligned_alloc(64, m_cap);
			h = marshal_handle_create_in_buffer(&st, schema, m_buf, m_size);
			marshal_transform(to_m, layout, h, msg, NULL);
			m_content = marshal_handle_in_buffer_used(h, NULL);
			used = marshal_handle_in_buffer_finish(h); marshal_handle_free(h);
			h = used ? marshal_handle_create_static(&st, m_buf, used, MARSHAL_VL_VERIFY_SILENT) : NULL;
			cs_inplace = h ? rosmarshal_checksum_marshal(its, h) : 1;
			cs_direct = h ? rosmarshal_checksum_marshal_direct(its, h) : 3;
			cs_copy = h && marshal_transform(to_c, h, layout, NULL, m_out) ? rosmarshal_checksum_c(its, m_out) : 2;
			if(h) rosmarshal_msg_fini_keep(its, m_out);
			ok = cs_cdr == cs0 && cs_inplace == cs0 && cs_copy == cs0 && cs_direct == cs0;
			if(!ok)
			{
				failures++;
				printf("%-31s %10s MISMATCH: original %016llx, CDR %016llx, Marshal in-place %016llx, Marshal copy-out %016llx, Marshal direct %016llx\n", c->name, label,
					(unsigned long long)cs0, (unsigned long long)cs_cdr, (unsigned long long)cs_inplace, (unsigned long long)cs_copy, (unsigned long long)cs_direct);
			}
			/* time measurements */
			MEASURE(pub_cdr, { size_t est = cdr_estimated_size(fts, msg); sink += cdr_serialize(fts, msg, cdr_buf, est); });
			MEASURE(pub_m, { MarshalHandleHeader st2, *h2 = marshal_handle_create_in_buffer(&st2, schema, m_buf, m_size);
				marshal_transform(to_m, layout, h2, msg, NULL); sink += marshal_handle_in_buffer_next_size(h2); sink += marshal_handle_in_buffer_finish(h2); marshal_handle_free(h2); });
			MEASURE(sub_cdr, { cdr_deserialize(fts, cdr_buf, cdr_len, cdr_out); sink += rosmarshal_checksum_c(its, cdr_out); });
			MEASURE(sub_copy, { MarshalHandleHeader st2, *h2 = marshal_handle_create_static(&st2, m_buf, used, MARSHAL_VL_VERIFY_SILENT);
				marshal_transform(to_c, h2, layout, NULL, m_out); sink += rosmarshal_checksum_c(its, m_out); rosmarshal_msg_fini_keep(its, m_out); });
			MEASURE(sub_inplace, { MarshalHandleHeader st2, *h2 = marshal_handle_create_static(&st2, m_buf, used, MARSHAL_VL_VERIFY_SILENT); sink += rosmarshal_checksum_marshal(its, h2); });
			MEASURE(sub_direct, { MarshalHandleHeader st2, *h2 = marshal_handle_create_static(&st2, m_buf, used, MARSHAL_VL_VERIFY_SILENT); sink += rosmarshal_checksum_marshal_direct(its, h2); });
			MEASURE(attach, { MarshalHandleHeader st2; sink += (uint64_t)(size_t)marshal_handle_create_static(&st2, m_buf, used, MARSHAL_VL_VERIFY_SILENT); });
			MEASURE(walk, { sink += rosmarshal_checksum_c(its, msg); });
			printf("%-31s %10s %11zu %11zu | %9.2f %9.2f | %9.2f %9.2f %9.2f %9.2f %9.2f %9.2f | %s\n", c->name, label, cdr_len, m_content,
				pub_cdr, pub_m, sub_cdr, sub_copy, sub_inplace, sub_direct, attach, walk, ok ? "ok" : "MISMATCH");
			if(csv) fprintf(csv, "%s,%zu,%s,%zu,%zu,%zu,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d\n", c->name, n, label, cdr_len, m_content, header_bytes,
				pub_cdr, pub_m, sub_cdr, sub_copy, sub_inplace, sub_direct, attach, walk, ok);
			rosmarshal_msg_destroy(its, msg); rosmarshal_msg_destroy(its, cdr_out); free(m_out); free(cdr_buf); free(m_buf);
		}
		marshal_transform_destroy(to_m); marshal_transform_destroy(to_c); marshal_handle_free(layout); marshal_handle_free(schema); free(schema_text);
	}
	if(csv) fclose(csv);
	printf("\n%d failure(s)\n", failures);
	return failures != 0;
}
