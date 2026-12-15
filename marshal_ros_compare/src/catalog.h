/* The message types and sizes in the comparison, with functions that fill them with realistic data. */
#ifndef CATALOG_H
#define CATALOG_H
#include <stddef.h>
#include <rosidl_runtime_c/message_type_support_struct.h>

#define CATALOG_MAX_SIZES 6
typedef struct {
	const char *name;          /* for example, "sensor_msgs/LaserScan" */
	const char *size_unit;     /* the unit of the size parameter, "" for messages that have a fixed size */
	const rosidl_message_type_support_t *(*introspection)(void);
	const rosidl_message_type_support_t *(*fastrtps)(void);
	void (*fill)(void *msg, size_t n); /* msg must be initialized, and n is one of sizes[] */
	size_t sizes[CATALOG_MAX_SIZES];
	int size_count;
	const char *(*size_label)(size_t n); /* optional label for the tables, for example "640x480" */
} CatalogEntry;

extern const CatalogEntry catalog[];
extern const int catalog_count;
const CatalogEntry *catalog_find(const char *name); /* find by full name or by short name ("LaserScan") */
#endif
