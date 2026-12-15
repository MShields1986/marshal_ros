/* Patch 7 regression test: a message needing more than 1024 deferred allocations
   (1500 items, each with its own string), transformed C struct -> Marshal -> C struct. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "marshal.h"
#include "marshal_inbuffer.h"
#include <time.h>
static double now_s(void){struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);return t.tv_sec+t.tv_nsec/1e9;}

typedef struct { char *data; uint64_t size; } Str;
typedef struct { Str name; uint32_t value; } Item;
typedef struct { Item *data; uint64_t size; } Items;

static const char *schema =
	"struct{\n"
	"	char *[name_size + 1]name;\n"
	"	uint64 name_size;\n"
	"	uint32 value;\n"
	"}Item;\n"
	"struct{\n"
	"	Item *[items_size]items;\n"
	"	uint64 items_size;\n"
	"}root;\n";

int main(int argc, char **argv)
{
	int n = argc > 1 ? atoi(argv[1]) : 1500, i, ok = 1;
	Items m, back; char (*names)[16] = malloc(n * 16);
	MarshalHandleHeader *layout = marshal_parser_from_c_code((char *)schema, 0, TRUE), *dst = marshal_parser_from_c_code((char *)schema, 0, FALSE);
	void *to_m, *to_c;
	setvbuf(stdout, NULL, _IONBF, 0);
	m.size = n; m.data = calloc(n, sizeof(Item));
	for(i = 0; i < n; i++) { snprintf(names[i], 16, "item_%d", i); m.data[i].name.data = names[i]; m.data[i].name.size = strlen(names[i]); m.data[i].value = i * 7; }
	to_m = marshal_transform_create(layout, dst, TRUE, FALSE);
	double t0 = now_s();
	if(!to_m || !marshal_transform(to_m, layout, dst, (uint8 *)&m, NULL)) { printf("FAIL C -> Marshal (%d items)\n", n); return 1; }
	printf("ok   C -> Marshal with %d items (%d+ allocations) %.3f s\n", n, n + 2, now_s() - t0); t0 = now_s();
	memset(&back, 0, sizeof back);
	to_c = marshal_transform_create(dst, layout, FALSE, TRUE);
	if(!to_c || !marshal_transform(to_c, dst, layout, NULL, (uint8 *)&back)) { printf("FAIL Marshal -> C\n"); return 1; }
	printf("     Marshal -> C %.3f s\n", now_s() - t0);
	ok = back.size == (uint64_t)n && back.data != NULL;
	for(i = 0; ok && i < n; i++)
		ok = back.data[i].value == (uint32_t)(i * 7) && back.data[i].name.data && !strcmp(back.data[i].name.data, names[i]);
	printf("%s round trip of all %d items\n", ok ? "ok  " : "FAIL", n);
	{	/* publish path: build the same message in a caller-provided buffer */
		size_t cap = marshal_handle_write_buffer_size(dst) + 4096, used; uint8 *buf = malloc(cap); MarshalHandleHeader st, *h;
		t0 = now_s();
		h = marshal_handle_create_in_buffer(&st, dst, buf, cap);
		if(!h || !marshal_transform(to_m, layout, h, (uint8 *)&m, NULL)) { printf("FAIL in-buffer transform\n"); return 1; }
		used = marshal_handle_in_buffer_finish(h);
		printf("%s in-buffer C -> Marshal %.3f s (used %zu of %zu)\n", used ? "ok  " : "FAIL", now_s() - t0, used, cap);
		ok = ok && used == cap;
		marshal_handle_free(h); free(buf);
	}
	return !ok;
}
