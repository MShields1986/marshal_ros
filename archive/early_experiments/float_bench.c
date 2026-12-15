/* Float-array publish cost (LaserScan-style float32[] ranges + intensities), in-buffer path.
   Writes the serialized bytes to argv[2] so builds with/without MARSHAL_LITTLE_ENDIAN can be compared.
   usage: float_bench <n_floats> <out_file> */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <time.h>
#include "marshal.h"
#include "marshal_inbuffer.h"

typedef struct { float *data; uint64_t size; } F32Seq;
typedef struct { float angle_min, angle_max, angle_increment, time_increment, scan_time, range_min, range_max; F32Seq ranges, intensities; } Scan;
static const char *schema =
	"struct{\n"
	"	float angle_min;\n	float angle_max;\n	float angle_increment;\n	float time_increment;\n	float scan_time;\n	float range_min;\n	float range_max;\n"
	"	float *[ranges_size]ranges;\n	uint64 ranges_size;\n"
	"	float *[intensities_size]intensities;\n	uint64 intensities_size;\n"
	"}root;\n";
static double now_us(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec * 1e6 + t.tv_nsec / 1e3; }
static int cmp(const void *a, const void *b) { double x = *(const double *)a, y = *(const double *)b; return x < y ? -1 : x > y; }

int main(int argc, char **argv)
{
	size_t n = argc > 1 ? strtoul(argv[1], NULL, 10) : 1000000, i, size, used = 0; int k, it = 50; double t[50];
	Scan s = {-3.14f, 3.14f, 0.001f, 0.0f, 0.1f, 0.1f, 30.0f, {0, 0}, {0, 0}};
	MarshalHandleHeader *layout = marshal_parser_from_c_code((char *)schema, 0, TRUE), *sch = marshal_parser_from_c_code((char *)schema, 0, FALSE), st, *h;
	void *cache = marshal_transform_create(layout, sch, TRUE, FALSE);
	uint8_t *buf; FILE *f;
	s.ranges.data = malloc(n * 4); s.intensities.data = malloc(n * 4); s.ranges.size = s.intensities.size = n;
	for(i = 0; i < n; i++) { s.ranges.data[i] = 1.0f + i * 0.001f; s.intensities.data[i] = (float)(i % 255); }
	size = marshal_handle_in_buffer_min_size(sch) + 2 * (n * 4 + 12 + MARSHAL_INBUFFER_MAX_ALIGN_PAD) + 64;
	buf = malloc(size); memset(buf, 0, size);
	for(k = 0; k < it; k++)
	{
		double t0 = now_us();
		h = marshal_handle_create_in_buffer(&st, sch, buf, size);
		if(!h || !marshal_transform(cache, layout, h, (uint8 *)&s, NULL)) { printf("FAIL transform\n"); return 1; }
		used = marshal_handle_in_buffer_finish(h);
		marshal_handle_free(h);
		t[k] = now_us() - t0;
	}
	qsort(t, it, 8, cmp);
	printf("%zu floats x2 (%.1f MB): in-buffer publish %.1f us, used %zu of %zu\n", n, n * 8 / 1e6, t[it / 2], used, size);
	if(argc > 2 && (f = fopen(argv[2], "wb"))) { fwrite(buf, 1, used, f); fclose(f); }
	{ /* memcpy baseline for the same bytes */
		uint8_t *d = malloc(n * 8); double v[50];
		for(k = 0; k < it; k++) { double t0 = now_us(); memcpy(d, s.ranges.data, n * 4); memcpy(d + n * 4, s.intensities.data, n * 4); __asm__ volatile("" :: "r"(d) : "memory"); v[k] = now_us() - t0; }
		qsort(v, it, 8, cmp); printf("baseline memcpy of both arrays: %.1f us\n", v[it / 2]);
	}
	return 0;
}
