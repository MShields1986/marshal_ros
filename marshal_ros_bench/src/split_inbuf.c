/* measure separately the time of the three in-buffer steps for Image */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <marshal_msg_schemas/ros_msgs.h>
#include "marshal.h"
#include "marshal_inbuffer.h"
static double now_us(void){struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);return t.tv_sec*1e6+t.tv_nsec/1e3;}
static int cmp(const void*a,const void*b){double x=*(double*)a,y=*(double*)b;return x<y?-1:x>y;}
int main(void)
{
	sensor_msgs_Image img = {0}; size_t i, size; int k, it = 100;
	double a[100], b[100], c[100];
	img.header.frame_id.data = "camera_optical"; img.header.frame_id.size = 14; img.encoding.data = "rgb8"; img.encoding.size = 4;
	img.height = 1080; img.width = 1920; img.step = 5760; img.data.size = 1920 * 1080 * 3; img.data.data = malloc(img.data.size);
	for(i = 0; i < img.data.size; i++) img.data.data[i] = (uint8_t)i;
	MarshalHandleHeader *layout = marshal_parser_from_c_code((char *)schema_image, 0, TRUE), *schema = marshal_parser_from_c_code((char *)schema_image, 0, FALSE), st, *h;
	void *cache = marshal_transform_create(layout, schema, TRUE, FALSE);
	size = marshal_handle_in_buffer_min_size(schema) + img.data.size + 14 + 1 + 4 + 1 + 3 * 12 + 64 + 200;
	uint8_t *buf = malloc(size); memset(buf, 0, size);
	for(k = 0; k < it; k++)
	{
		double t0 = now_us(), t1, t2;
		h = marshal_handle_create_in_buffer(&st, schema, buf, size); t1 = now_us();
		marshal_transform(cache, layout, h, (uint8 *)&img, NULL); t2 = now_us();
		marshal_handle_in_buffer_finish(h); marshal_handle_free(h);
		a[k] = t1 - t0; b[k] = t2 - t1; c[k] = now_us() - t2;
	}
	qsort(a, it, 8, cmp); qsort(b, it, 8, cmp); qsort(c, it, 8, cmp);
	printf("create %.1f  transform %.1f  finish+free %.1f us\n", a[it/2], b[it/2], c[it/2]);
	return 0;
}
