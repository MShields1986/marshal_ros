#include <fastcdr/Cdr.h>
#include <fastcdr/FastBuffer.h>
#include <fastcdr/exceptions/Exception.h>
#include <rosidl_typesupport_fastrtps_cpp/message_type_support.h>
#include "cdr_glue.h"

static const message_type_support_callbacks_t *cb(const rosidl_message_type_support_t *ts)
{
	return static_cast<const message_type_support_callbacks_t *>(ts->data);
}

extern "C" size_t cdr_estimated_size(const rosidl_message_type_support_t *ts, const void *msg)
{
	return 4 + cb(ts)->get_serialized_size(msg);
}

extern "C" size_t cdr_serialize(const rosidl_message_type_support_t *ts, const void *msg, uint8_t *buf, size_t cap)
{
	eprosima::fastcdr::FastBuffer fb(reinterpret_cast<char *>(buf), cap);
	eprosima::fastcdr::Cdr ser(fb, eprosima::fastcdr::Cdr::DEFAULT_ENDIAN, eprosima::fastcdr::Cdr::DDS_CDR);
	try {
		ser.serialize_encapsulation();
		if(!cb(ts)->cdr_serialize(msg, ser))
			return 0;
	} catch(...) {
		return 0;
	}
	return ser.getSerializedDataLength();
}

extern "C" int cdr_deserialize(const rosidl_message_type_support_t *ts, const uint8_t *buf, size_t len, void *msg)
{
	eprosima::fastcdr::FastBuffer fb(reinterpret_cast<char *>(const_cast<uint8_t *>(buf)), len);
	eprosima::fastcdr::Cdr de(fb, eprosima::fastcdr::Cdr::DEFAULT_ENDIAN, eprosima::fastcdr::Cdr::DDS_CDR);
	try {
		de.read_encapsulation();
		return cb(ts)->cdr_deserialize(de, msg) ? 1 : 0;
	} catch(...) {
		return 0;
	}
}
