/* Isolate which schema constructs the C-memory -> Marshal transform handles. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "marshal.h"
static int run(const char *name, const char *schema, void *mem)
{
	MarshalHandleHeader *L = marshal_parser_from_c_code((char *)schema, 0, TRUE), *D = marshal_parser_from_c_code((char *)schema, 0, FALSE);
	void *c; int ok;
	if(!L || !D) { printf("%-22s parse FAIL\n", name); return 0; }
	c = marshal_transform_create(L, D, TRUE, FALSE);
	if(!c) { printf("%-22s compile FAIL\n", name); return 0; }
	ok = marshal_transform(c, L, D, mem, NULL);
	printf("%-22s transform %s\n", name, ok ? "OK" : "returned FALSE");
	if(getenv("PRINT")) marshal_print(D, NULL, FALSE);
	return ok;
}
int main(int argc, char **argv)
{
	int which = argc > 1 ? atoi(argv[1]) : 0;
	setvbuf(stdout, NULL, _IONBF, 0);
	if(which == 0 || which == 1) { struct { int32_t a; double b; } m = {5, 2.5};
		run("scalars", "struct{\n int32 aaa;\n double bbb;\n}root;\n", &m); }
	if(which == 0 || which == 2) { struct { struct { int32_t s; uint32_t n; } t; double x; } m = {{1, 2}, 3};
		run("nested by value", "struct{\n int32 sss;\n uint32 nnn;\n}Time;\nstruct{\n Time stamp;\n double xxx;\n}root;\n", &m); }
	if(which == 0 || which == 3) { struct { char *d; uint64_t len; } m = {"map", 3};
		run("string [len] u64", "struct{\n char *[len]name;\n uint64 len;\n}root;\n", &m); }
	if(which == 0 || which == 4) { struct { char *d; uint32_t len; } m = {"map", 3};
		run("string [len] u32", "struct{\n char *[len]name;\n uint32 len;\n}root;\n", &m); }
	if(which == 0 || which == 5) { struct { char *d; } m = {"map"};
		run("string null-term", "struct{\n char *name;\n}root;\n", &m); }
	if(which == 0 || which == 6) { struct { char *d; uint64_t len, cap; } m = {"map", 3, 4};
		run("string len+cap", "struct{\n char *[len]name;\n uint64 len;\n uint64 cap;\n}root;\n", &m); }
	if(which == 0 || which == 7) { uint8_t px[6] = {1,2,3,4,5,6}; struct { uint8_t *d; uint64_t len; } m = {px, 6};
		run("u8 seq [len]", "struct{\n uint8 *[len]data;\n uint64 len;\n}root;\n", &m); }
	if(which == 0 || which == 8) { struct { struct { int32_t s; uint32_t n; } t; char *d; uint64_t len; } m = {{1, 2}, "map", 3};
		run("nested + string", "struct{\n int32 sss;\n uint32 nnn;\n}Time;\nstruct{\n Time stamp;\n char *[len]name;\n uint64 len;\n}root;\n", &m); }
	if(which == 0 || which == 9) { struct { struct { struct { int32_t s; uint32_t n; } t; char *d; uint64_t len; } h; double x; } m = {{{1, 2}, "map", 3}, 4};
		run("2-level nested+string", "struct{\n int32 sss;\n uint32 nnn;\n}Time;\nstruct{\n Time stamp;\n char *[len]name;\n uint64 len;\n}Header;\nstruct{\n Header header;\n double xxx;\n}root;\n", &m); }
	return 0;
}
