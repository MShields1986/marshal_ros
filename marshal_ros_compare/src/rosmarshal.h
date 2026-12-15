/* Interface between ROS 2 C messages (rosidl_generator_c and introspection) and Marshal.
   - rosmarshal_schema: make a Marshal schema for the rosidl C struct layout of a message type. The data comes
     from rosidl_typesupport_introspection_c. This function is a prototype of a rosidl generator.
   - rosmarshal_checksum_c and rosmarshal_checksum_marshal: calculate a checksum from each field of a message.
     The message is a C struct, or it is in a Marshal buffer. The two functions read the same values in the same
     sequence. Thus, if the checksums are equal, the encode step did not change the content. The benchmarks
     also use these functions to read the full message. */
#ifndef ROSMARSHAL_H
#define ROSMARSHAL_H
#ifdef __cplusplus
extern "C" {
#endif
#include <stddef.h>
#include <stdint.h>
#include <rosidl_runtime_c/message_type_support_struct.h>
#ifndef MARSHAL_TYPE_ROOT_STRUCT
#include "marshal.h"
#endif

/* Return the schema text in memory from malloc. The root struct is the message. Return NULL if the type has
   field types that are not supported (long double, wchar, wstring). */
char *rosmarshal_schema(const rosidl_message_type_support_t *introspection_ts);

uint64_t rosmarshal_checksum_c(const rosidl_message_type_support_t *introspection_ts, const void *msg);
uint64_t rosmarshal_checksum_marshal(const rosidl_message_type_support_t *introspection_ts, MarshalHandleHeader *h); /* with the Marshal access API (finds fields by name) */
uint64_t rosmarshal_checksum_marshal_direct(const rosidl_message_type_support_t *introspection_ts, MarshalHandleHeader *h); /* with offsets calculated one time for each type */

/* utility functions */
void *rosmarshal_msg_create(const rosidl_message_type_support_t *introspection_ts); /* calloc + init */
void rosmarshal_msg_destroy(const rosidl_message_type_support_t *introspection_ts, void *msg); /* fini + free */
void rosmarshal_msg_fini_keep(const rosidl_message_type_support_t *introspection_ts, void *msg); /* fini + set to zero, but keep the memory */
size_t rosmarshal_msg_size(const rosidl_message_type_support_t *introspection_ts);
#ifdef __cplusplus
}
#endif
#endif
