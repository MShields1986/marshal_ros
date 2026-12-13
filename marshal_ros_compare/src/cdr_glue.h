/* CDR (de)serialization of ROS 2 C messages exactly as rmw_zenoh does it: Fast-CDR with the
   rosidl_typesupport_fastrtps_c callbacks, DDS_CDR encapsulation, size = 4 + get_serialized_size. */
#ifndef CDR_GLUE_H
#define CDR_GLUE_H
#include <stddef.h>
#include <stdint.h>
#include <rosidl_runtime_c/message_type_support_struct.h>
#ifdef __cplusplus
extern "C" {
#endif
size_t cdr_estimated_size(const rosidl_message_type_support_t *fastrtps_ts, const void *msg);
size_t cdr_serialize(const rosidl_message_type_support_t *fastrtps_ts, const void *msg, uint8_t *buf, size_t cap); /* returns bytes written, 0 on failure */
int cdr_deserialize(const rosidl_message_type_support_t *fastrtps_ts, const uint8_t *buf, size_t len, void *msg); /* 1 on success */
#ifdef __cplusplus
}
#endif
#endif
