/* Serialize and deserialize ROS 2 C messages as CDR, with the same method as rmw_zenoh. The code uses Fast-CDR
   with the rosidl_typesupport_fastrtps_c callbacks. The encapsulation is DDS_CDR. The size is
   4 + get_serialized_size. */
#ifndef CDR_GLUE_H
#define CDR_GLUE_H
#include <stddef.h>
#include <stdint.h>
#include <rosidl_runtime_c/message_type_support_struct.h>
#ifdef __cplusplus
extern "C" {
#endif
size_t cdr_estimated_size(const rosidl_message_type_support_t *fastrtps_ts, const void *msg);
size_t cdr_serialize(const rosidl_message_type_support_t *fastrtps_ts, const void *msg, uint8_t *buf, size_t cap); /* returns the number of bytes written, or 0 if there is a failure */
int cdr_deserialize(const rosidl_message_type_support_t *fastrtps_ts, const uint8_t *buf, size_t len, void *msg); /* returns 1 if the operation was successful */
#ifdef __cplusplus
}
#endif
#endif
