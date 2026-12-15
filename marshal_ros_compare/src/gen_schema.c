/* Print the Marshal schema for a catalog type. The program generates the schema from ROS 2 introspection data,
   and makes sure that Marshal accepts it.
   usage: gen_schema <type | all>     (type: for example, sensor_msgs/LaserScan or LaserScan)
          gen_schema --list           (prints "<short type> <size> <cdr bytes> <label>" for each catalog entry, for scripts) */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "marshal.h"
#include "marshal_inbuffer.h"
#include "rosmarshal.h"
#include "catalog.h"
#include "cdr_glue.h"
#include "rosmarshal.h"
int main(int argc, char **argv)
{
	int i, k, bad = 0;
	if(argc > 1 && !strcmp(argv[1], "--list"))
	{
		for(i = 0; i < catalog_count; i++)
			for(k = 0; k < catalog[i].size_count; k++)
			{
				const CatalogEntry *c = &catalog[i]; void *m = rosmarshal_msg_create(c->introspection()); size_t n = c->sizes[k];
				c->fill(m, n);
				printf("%s %zu %zu %s\n", strchr(c->name, '/') + 1, n, cdr_estimated_size(c->fastrtps(), m), c->size_label ? c->size_label(n) : *c->size_unit ? c->size_unit : "fixed");
				rosmarshal_msg_destroy(c->introspection(), m);
			}
		return 0;
	}
	for(i = 0; i < catalog_count; i++)
	{
		const CatalogEntry *c = &catalog[i]; char *text; MarshalHandleHeader *l, *s;
		if(argc > 1 && strcmp(argv[1], "all") && catalog_find(argv[1]) != c) continue;
		text = rosmarshal_schema(c->introspection());
		l = text ? marshal_parser_from_c_code(text, 0, TRUE) : NULL; s = text ? marshal_parser_from_c_code(text, 0, FALSE) : NULL;
		printf("// %s: %s, schema header %zu bytes\n%s\n", c->name, l && s ? "parsed" : "FAILED", s ? marshal_handle_header_size(s) : 0, text ? text : "(unsupported)");
		bad += !(l && s);
	}
	return bad != 0;
}
