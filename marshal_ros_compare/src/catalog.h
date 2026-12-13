/* The message types and sizes compared, with realistic fill functions. */
#ifndef CATALOG_H
#define CATALOG_H
#include <stddef.h>
#include <rosidl_runtime_c/message_type_support_struct.h>

#define CATALOG_MAX_SIZES 6
typedef struct {
	const char *name;          /* e.g. "sensor_msgs/LaserScan" */
	const char *size_unit;     /* what the size parameter counts, "" for fixed-size messages */
	const rosidl_message_type_support_t *(*introspection)(void);
	const rosidl_message_type_support_t *(*fastrtps)(void);
	void (*fill)(void *msg, size_t n); /* msg is initialised; n is one of sizes[] */
	size_t sizes[CATALOG_MAX_SIZES];
	int size_count;
	const char *(*size_label)(size_t n); /* optional pretty label, e.g. "640x480" */
} CatalogEntry;

extern const CatalogEntry catalog[];
extern const int catalog_count;
const CatalogEntry *catalog_find(const char *name); /* by full name or short name ("LaserScan") */
#endif
