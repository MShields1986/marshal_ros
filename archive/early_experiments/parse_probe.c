/* Parse a Marshal C-like schema file as memory layout and as marshal format, print result. */
#include <stdio.h>
#include <stdlib.h>
#include "marshal.h"
static char *slurp(const char *p){FILE *f=fopen(p,"rb");long n;char *b;if(!f)return NULL;fseek(f,0,SEEK_END);n=ftell(f);rewind(f);b=malloc(n+1);fread(b,1,n,f);b[n]=0;fclose(f);return b;}
int main(int argc,char **argv){
	char *s=slurp(argv[1]); MarshalHandleHeader *h; int mem=argc>2?atoi(argv[2]):1;
	if(!s){printf("cannot read %s\n",argv[1]);return 2;}
	h=marshal_parser_from_c_code(s,0,mem);
	printf("parse(memory_layout=%d): %s\n",mem,h?"OK":"FAILED");
	if(h){marshal_print(h,NULL,FALSE);marshal_handle_free(h);}
	return h?0:1;
}
