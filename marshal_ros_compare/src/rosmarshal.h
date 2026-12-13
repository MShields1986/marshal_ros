/* Generic glue between ROS 2 C messages (rosidl_generator_c + introspection) and Marshal.
   - rosmarshal_schema: generate a Marshal schema that describes the rosidl C struct layout of any
     message type, from its rosidl_typesupport_introspection_c data (prototype of a rosidl generator).
   - rosmarshal_checksum_c / rosmarshal_checksum_marshal: walk every field of a message (as a C struct,
     or in place inside a Marshal buffer) and fold it into a checksum. Both walks visit the same values
     in the same order, so equal checksums mean the content survived the encoding. The walk is also the
     "consume the whole message" workload used in the benchmarks. */
#ifndef ROSMARSHAL_H
#define ROSMARSHAL_H
#include <stddef.h>
#include <stdint.h>
#include <rosidl_runtime_c/message_type_support_struct.h>
#ifndef MARSHAL_TYPE_ROOT_STRUCT
#include "marshal.h"
#endif

/* Returns a malloc'd schema text (root struct = the message), or NULL if the type uses unsupported
   field types (long double, wchar, wstring). */
char *rosmarshal_schema(const rosidl_message_type_support_t *introspection_ts);

uint64_t rosmarshal_checksum_c(const rosidl_message_type_support_t *introspection_ts, const void *msg);
uint64_t rosmarshal_checksum_marshal(const rosidl_message_type_support_t *introspection_ts, MarshalHandleHeader *h); /* via the Marshal access API (name lookups) */
uint64_t rosmarshal_checksum_marshal_direct(const rosidl_message_type_support_t *introspection_ts, MarshalHandleHeader *h); /* offsets resolved once per type */

/* helpers */
void *rosmarshal_msg_create(const rosidl_message_type_support_t *introspection_ts); /* calloc + init */
void rosmarshal_msg_destroy(const rosidl_message_type_support_t *introspection_ts, void *msg); /* fini + free */
void rosmarshal_msg_fini_keep(const rosidl_message_type_support_t *introspection_ts, void *msg); /* fini + zero, keep the memory */
size_t rosmarshal_msg_size(const rosidl_message_type_support_t *introspection_ts);
#endif
