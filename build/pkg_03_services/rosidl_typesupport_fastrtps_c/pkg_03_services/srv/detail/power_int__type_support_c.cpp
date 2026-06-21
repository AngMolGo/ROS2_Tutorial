// generated from rosidl_typesupport_fastrtps_c/resource/idl__type_support_c.cpp.em
// with input from pkg_03_services:srv/PowerInt.idl
// generated code does not contain a copyright notice
#include "pkg_03_services/srv/detail/power_int__rosidl_typesupport_fastrtps_c.h"


#include <cassert>
#include <cstddef>
#include <limits>
#include <string>
#include "rosidl_typesupport_fastrtps_c/identifier.h"
#include "rosidl_typesupport_fastrtps_c/serialization_helpers.hpp"
#include "rosidl_typesupport_fastrtps_c/wstring_conversion.hpp"
#include "rosidl_typesupport_fastrtps_cpp/message_type_support.h"
#include "pkg_03_services/msg/rosidl_typesupport_fastrtps_c__visibility_control.h"
#include "pkg_03_services/srv/detail/power_int__struct.h"
#include "pkg_03_services/srv/detail/power_int__functions.h"
#include "fastcdr/Cdr.h"

#ifndef _WIN32
# pragma GCC diagnostic push
# pragma GCC diagnostic ignored "-Wunused-parameter"
# ifdef __clang__
#  pragma clang diagnostic ignored "-Wdeprecated-register"
#  pragma clang diagnostic ignored "-Wreturn-type-c-linkage"
# endif
#endif
#ifndef _WIN32
# pragma GCC diagnostic pop
#endif

// includes and forward declarations of message dependencies and their conversion functions

#if defined(__cplusplus)
extern "C"
{
#endif


// forward declare type support functions


using _PowerInt_Request__ros_msg_type = pkg_03_services__srv__PowerInt_Request;


ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_03_services
bool cdr_serialize_pkg_03_services__srv__PowerInt_Request(
  const pkg_03_services__srv__PowerInt_Request * ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  // Field name: base
  {
    cdr << ros_message->base;
  }

  // Field name: exponent
  {
    cdr << ros_message->exponent;
  }

  return true;
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_03_services
bool cdr_deserialize_pkg_03_services__srv__PowerInt_Request(
  eprosima::fastcdr::Cdr & cdr,
  pkg_03_services__srv__PowerInt_Request * ros_message)
{
  // Field name: base
  {
    cdr >> ros_message->base;
  }

  // Field name: exponent
  {
    cdr >> ros_message->exponent;
  }

  return true;
}  // NOLINT(readability/fn_size)


ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_03_services
size_t get_serialized_size_pkg_03_services__srv__PowerInt_Request(
  const void * untyped_ros_message,
  size_t current_alignment)
{
  const _PowerInt_Request__ros_msg_type * ros_message = static_cast<const _PowerInt_Request__ros_msg_type *>(untyped_ros_message);
  (void)ros_message;
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  (void)padding;
  (void)wchar_size;

  // Field name: base
  {
    size_t item_size = sizeof(ros_message->base);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: exponent
  {
    size_t item_size = sizeof(ros_message->exponent);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  return current_alignment - initial_alignment;
}


ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_03_services
size_t max_serialized_size_pkg_03_services__srv__PowerInt_Request(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment)
{
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  size_t last_member_size = 0;
  (void)last_member_size;
  (void)padding;
  (void)wchar_size;

  full_bounded = true;
  is_plain = true;

  // Field name: base
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint64_t);
    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }

  // Field name: exponent
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint64_t);
    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }


  size_t ret_val = current_alignment - initial_alignment;
  if (is_plain) {
    // All members are plain, and type is not empty.
    // We still need to check that the in-memory alignment
    // is the same as the CDR mandated alignment.
    using DataType = pkg_03_services__srv__PowerInt_Request;
    is_plain =
      (
      offsetof(DataType, exponent) +
      last_member_size
      ) == ret_val;
  }
  return ret_val;
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_03_services
bool cdr_serialize_key_pkg_03_services__srv__PowerInt_Request(
  const pkg_03_services__srv__PowerInt_Request * ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  // Field name: base
  {
    cdr << ros_message->base;
  }

  // Field name: exponent
  {
    cdr << ros_message->exponent;
  }

  return true;
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_03_services
size_t get_serialized_size_key_pkg_03_services__srv__PowerInt_Request(
  const void * untyped_ros_message,
  size_t current_alignment)
{
  const _PowerInt_Request__ros_msg_type * ros_message = static_cast<const _PowerInt_Request__ros_msg_type *>(untyped_ros_message);
  (void)ros_message;

  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  (void)padding;
  (void)wchar_size;

  // Field name: base
  {
    size_t item_size = sizeof(ros_message->base);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: exponent
  {
    size_t item_size = sizeof(ros_message->exponent);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  return current_alignment - initial_alignment;
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_03_services
size_t max_serialized_size_key_pkg_03_services__srv__PowerInt_Request(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment)
{
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  size_t last_member_size = 0;
  (void)last_member_size;
  (void)padding;
  (void)wchar_size;

  full_bounded = true;
  is_plain = true;
  // Field name: base
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint64_t);
    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }

  // Field name: exponent
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint64_t);
    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }

  size_t ret_val = current_alignment - initial_alignment;
  if (is_plain) {
    // All members are plain, and type is not empty.
    // We still need to check that the in-memory alignment
    // is the same as the CDR mandated alignment.
    using DataType = pkg_03_services__srv__PowerInt_Request;
    is_plain =
      (
      offsetof(DataType, exponent) +
      last_member_size
      ) == ret_val;
  }
  return ret_val;
}


static bool _PowerInt_Request__cdr_serialize(
  const void * untyped_ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  const pkg_03_services__srv__PowerInt_Request * ros_message = static_cast<const pkg_03_services__srv__PowerInt_Request *>(untyped_ros_message);
  (void)ros_message;
  return cdr_serialize_pkg_03_services__srv__PowerInt_Request(ros_message, cdr);
}

static bool _PowerInt_Request__cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  void * untyped_ros_message)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  pkg_03_services__srv__PowerInt_Request * ros_message = static_cast<pkg_03_services__srv__PowerInt_Request *>(untyped_ros_message);
  (void)ros_message;
  return cdr_deserialize_pkg_03_services__srv__PowerInt_Request(cdr, ros_message);
}

static uint32_t _PowerInt_Request__get_serialized_size(const void * untyped_ros_message)
{
  return static_cast<uint32_t>(
    get_serialized_size_pkg_03_services__srv__PowerInt_Request(
      untyped_ros_message, 0));
}

static size_t _PowerInt_Request__max_serialized_size(char & bounds_info)
{
  bool full_bounded;
  bool is_plain;
  size_t ret_val;

  ret_val = max_serialized_size_pkg_03_services__srv__PowerInt_Request(
    full_bounded, is_plain, 0);

  bounds_info =
    is_plain ? ROSIDL_TYPESUPPORT_FASTRTPS_PLAIN_TYPE :
    full_bounded ? ROSIDL_TYPESUPPORT_FASTRTPS_BOUNDED_TYPE : ROSIDL_TYPESUPPORT_FASTRTPS_UNBOUNDED_TYPE;
  return ret_val;
}


static message_type_support_callbacks_t __callbacks_PowerInt_Request = {
  "pkg_03_services::srv",
  "PowerInt_Request",
  _PowerInt_Request__cdr_serialize,
  _PowerInt_Request__cdr_deserialize,
  _PowerInt_Request__get_serialized_size,
  _PowerInt_Request__max_serialized_size,
  nullptr
};

static rosidl_message_type_support_t _PowerInt_Request__type_support = {
  rosidl_typesupport_fastrtps_c__identifier,
  &__callbacks_PowerInt_Request,
  get_message_typesupport_handle_function,
  &pkg_03_services__srv__PowerInt_Request__get_type_hash,
  &pkg_03_services__srv__PowerInt_Request__get_type_description,
  &pkg_03_services__srv__PowerInt_Request__get_type_description_sources,
};

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, pkg_03_services, srv, PowerInt_Request)() {
  return &_PowerInt_Request__type_support;
}

#if defined(__cplusplus)
}
#endif

// already included above
// #include <cassert>
// already included above
// #include <cstddef>
// already included above
// #include <limits>
// already included above
// #include <string>
// already included above
// #include "rosidl_typesupport_fastrtps_c/identifier.h"
// already included above
// #include "rosidl_typesupport_fastrtps_c/serialization_helpers.hpp"
// already included above
// #include "rosidl_typesupport_fastrtps_c/wstring_conversion.hpp"
// already included above
// #include "rosidl_typesupport_fastrtps_cpp/message_type_support.h"
// already included above
// #include "pkg_03_services/msg/rosidl_typesupport_fastrtps_c__visibility_control.h"
// already included above
// #include "pkg_03_services/srv/detail/power_int__struct.h"
// already included above
// #include "pkg_03_services/srv/detail/power_int__functions.h"
// already included above
// #include "fastcdr/Cdr.h"

#ifndef _WIN32
# pragma GCC diagnostic push
# pragma GCC diagnostic ignored "-Wunused-parameter"
# ifdef __clang__
#  pragma clang diagnostic ignored "-Wdeprecated-register"
#  pragma clang diagnostic ignored "-Wreturn-type-c-linkage"
# endif
#endif
#ifndef _WIN32
# pragma GCC diagnostic pop
#endif

// includes and forward declarations of message dependencies and their conversion functions

#if defined(__cplusplus)
extern "C"
{
#endif


// forward declare type support functions


using _PowerInt_Response__ros_msg_type = pkg_03_services__srv__PowerInt_Response;


ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_03_services
bool cdr_serialize_pkg_03_services__srv__PowerInt_Response(
  const pkg_03_services__srv__PowerInt_Response * ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  // Field name: result
  {
    cdr << ros_message->result;
  }

  return true;
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_03_services
bool cdr_deserialize_pkg_03_services__srv__PowerInt_Response(
  eprosima::fastcdr::Cdr & cdr,
  pkg_03_services__srv__PowerInt_Response * ros_message)
{
  // Field name: result
  {
    cdr >> ros_message->result;
  }

  return true;
}  // NOLINT(readability/fn_size)


ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_03_services
size_t get_serialized_size_pkg_03_services__srv__PowerInt_Response(
  const void * untyped_ros_message,
  size_t current_alignment)
{
  const _PowerInt_Response__ros_msg_type * ros_message = static_cast<const _PowerInt_Response__ros_msg_type *>(untyped_ros_message);
  (void)ros_message;
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  (void)padding;
  (void)wchar_size;

  // Field name: result
  {
    size_t item_size = sizeof(ros_message->result);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  return current_alignment - initial_alignment;
}


ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_03_services
size_t max_serialized_size_pkg_03_services__srv__PowerInt_Response(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment)
{
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  size_t last_member_size = 0;
  (void)last_member_size;
  (void)padding;
  (void)wchar_size;

  full_bounded = true;
  is_plain = true;

  // Field name: result
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint64_t);
    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }


  size_t ret_val = current_alignment - initial_alignment;
  if (is_plain) {
    // All members are plain, and type is not empty.
    // We still need to check that the in-memory alignment
    // is the same as the CDR mandated alignment.
    using DataType = pkg_03_services__srv__PowerInt_Response;
    is_plain =
      (
      offsetof(DataType, result) +
      last_member_size
      ) == ret_val;
  }
  return ret_val;
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_03_services
bool cdr_serialize_key_pkg_03_services__srv__PowerInt_Response(
  const pkg_03_services__srv__PowerInt_Response * ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  // Field name: result
  {
    cdr << ros_message->result;
  }

  return true;
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_03_services
size_t get_serialized_size_key_pkg_03_services__srv__PowerInt_Response(
  const void * untyped_ros_message,
  size_t current_alignment)
{
  const _PowerInt_Response__ros_msg_type * ros_message = static_cast<const _PowerInt_Response__ros_msg_type *>(untyped_ros_message);
  (void)ros_message;

  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  (void)padding;
  (void)wchar_size;

  // Field name: result
  {
    size_t item_size = sizeof(ros_message->result);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  return current_alignment - initial_alignment;
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_03_services
size_t max_serialized_size_key_pkg_03_services__srv__PowerInt_Response(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment)
{
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  size_t last_member_size = 0;
  (void)last_member_size;
  (void)padding;
  (void)wchar_size;

  full_bounded = true;
  is_plain = true;
  // Field name: result
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint64_t);
    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }

  size_t ret_val = current_alignment - initial_alignment;
  if (is_plain) {
    // All members are plain, and type is not empty.
    // We still need to check that the in-memory alignment
    // is the same as the CDR mandated alignment.
    using DataType = pkg_03_services__srv__PowerInt_Response;
    is_plain =
      (
      offsetof(DataType, result) +
      last_member_size
      ) == ret_val;
  }
  return ret_val;
}


static bool _PowerInt_Response__cdr_serialize(
  const void * untyped_ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  const pkg_03_services__srv__PowerInt_Response * ros_message = static_cast<const pkg_03_services__srv__PowerInt_Response *>(untyped_ros_message);
  (void)ros_message;
  return cdr_serialize_pkg_03_services__srv__PowerInt_Response(ros_message, cdr);
}

static bool _PowerInt_Response__cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  void * untyped_ros_message)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  pkg_03_services__srv__PowerInt_Response * ros_message = static_cast<pkg_03_services__srv__PowerInt_Response *>(untyped_ros_message);
  (void)ros_message;
  return cdr_deserialize_pkg_03_services__srv__PowerInt_Response(cdr, ros_message);
}

static uint32_t _PowerInt_Response__get_serialized_size(const void * untyped_ros_message)
{
  return static_cast<uint32_t>(
    get_serialized_size_pkg_03_services__srv__PowerInt_Response(
      untyped_ros_message, 0));
}

static size_t _PowerInt_Response__max_serialized_size(char & bounds_info)
{
  bool full_bounded;
  bool is_plain;
  size_t ret_val;

  ret_val = max_serialized_size_pkg_03_services__srv__PowerInt_Response(
    full_bounded, is_plain, 0);

  bounds_info =
    is_plain ? ROSIDL_TYPESUPPORT_FASTRTPS_PLAIN_TYPE :
    full_bounded ? ROSIDL_TYPESUPPORT_FASTRTPS_BOUNDED_TYPE : ROSIDL_TYPESUPPORT_FASTRTPS_UNBOUNDED_TYPE;
  return ret_val;
}


static message_type_support_callbacks_t __callbacks_PowerInt_Response = {
  "pkg_03_services::srv",
  "PowerInt_Response",
  _PowerInt_Response__cdr_serialize,
  _PowerInt_Response__cdr_deserialize,
  _PowerInt_Response__get_serialized_size,
  _PowerInt_Response__max_serialized_size,
  nullptr
};

static rosidl_message_type_support_t _PowerInt_Response__type_support = {
  rosidl_typesupport_fastrtps_c__identifier,
  &__callbacks_PowerInt_Response,
  get_message_typesupport_handle_function,
  &pkg_03_services__srv__PowerInt_Response__get_type_hash,
  &pkg_03_services__srv__PowerInt_Response__get_type_description,
  &pkg_03_services__srv__PowerInt_Response__get_type_description_sources,
};

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, pkg_03_services, srv, PowerInt_Response)() {
  return &_PowerInt_Response__type_support;
}

#if defined(__cplusplus)
}
#endif

// already included above
// #include <cassert>
// already included above
// #include <cstddef>
// already included above
// #include <limits>
// already included above
// #include <string>
// already included above
// #include "rosidl_typesupport_fastrtps_c/identifier.h"
// already included above
// #include "rosidl_typesupport_fastrtps_c/serialization_helpers.hpp"
// already included above
// #include "rosidl_typesupport_fastrtps_c/wstring_conversion.hpp"
// already included above
// #include "rosidl_typesupport_fastrtps_cpp/message_type_support.h"
// already included above
// #include "pkg_03_services/msg/rosidl_typesupport_fastrtps_c__visibility_control.h"
// already included above
// #include "pkg_03_services/srv/detail/power_int__struct.h"
// already included above
// #include "pkg_03_services/srv/detail/power_int__functions.h"
// already included above
// #include "fastcdr/Cdr.h"

#ifndef _WIN32
# pragma GCC diagnostic push
# pragma GCC diagnostic ignored "-Wunused-parameter"
# ifdef __clang__
#  pragma clang diagnostic ignored "-Wdeprecated-register"
#  pragma clang diagnostic ignored "-Wreturn-type-c-linkage"
# endif
#endif
#ifndef _WIN32
# pragma GCC diagnostic pop
#endif

// includes and forward declarations of message dependencies and their conversion functions

#if defined(__cplusplus)
extern "C"
{
#endif

#include "service_msgs/msg/detail/service_event_info__functions.h"  // info

// forward declare type support functions

bool cdr_serialize_pkg_03_services__srv__PowerInt_Request(
  const pkg_03_services__srv__PowerInt_Request * ros_message,
  eprosima::fastcdr::Cdr & cdr);

bool cdr_deserialize_pkg_03_services__srv__PowerInt_Request(
  eprosima::fastcdr::Cdr & cdr,
  pkg_03_services__srv__PowerInt_Request * ros_message);

size_t get_serialized_size_pkg_03_services__srv__PowerInt_Request(
  const void * untyped_ros_message,
  size_t current_alignment);

size_t max_serialized_size_pkg_03_services__srv__PowerInt_Request(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);

bool cdr_serialize_key_pkg_03_services__srv__PowerInt_Request(
  const pkg_03_services__srv__PowerInt_Request * ros_message,
  eprosima::fastcdr::Cdr & cdr);

size_t get_serialized_size_key_pkg_03_services__srv__PowerInt_Request(
  const void * untyped_ros_message,
  size_t current_alignment);

size_t max_serialized_size_key_pkg_03_services__srv__PowerInt_Request(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);

const rosidl_message_type_support_t *
  ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, pkg_03_services, srv, PowerInt_Request)();

bool cdr_serialize_pkg_03_services__srv__PowerInt_Response(
  const pkg_03_services__srv__PowerInt_Response * ros_message,
  eprosima::fastcdr::Cdr & cdr);

bool cdr_deserialize_pkg_03_services__srv__PowerInt_Response(
  eprosima::fastcdr::Cdr & cdr,
  pkg_03_services__srv__PowerInt_Response * ros_message);

size_t get_serialized_size_pkg_03_services__srv__PowerInt_Response(
  const void * untyped_ros_message,
  size_t current_alignment);

size_t max_serialized_size_pkg_03_services__srv__PowerInt_Response(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);

bool cdr_serialize_key_pkg_03_services__srv__PowerInt_Response(
  const pkg_03_services__srv__PowerInt_Response * ros_message,
  eprosima::fastcdr::Cdr & cdr);

size_t get_serialized_size_key_pkg_03_services__srv__PowerInt_Response(
  const void * untyped_ros_message,
  size_t current_alignment);

size_t max_serialized_size_key_pkg_03_services__srv__PowerInt_Response(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);

const rosidl_message_type_support_t *
  ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, pkg_03_services, srv, PowerInt_Response)();

ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_pkg_03_services
bool cdr_serialize_service_msgs__msg__ServiceEventInfo(
  const service_msgs__msg__ServiceEventInfo * ros_message,
  eprosima::fastcdr::Cdr & cdr);

ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_pkg_03_services
bool cdr_deserialize_service_msgs__msg__ServiceEventInfo(
  eprosima::fastcdr::Cdr & cdr,
  service_msgs__msg__ServiceEventInfo * ros_message);

ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_pkg_03_services
size_t get_serialized_size_service_msgs__msg__ServiceEventInfo(
  const void * untyped_ros_message,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_pkg_03_services
size_t max_serialized_size_service_msgs__msg__ServiceEventInfo(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_pkg_03_services
bool cdr_serialize_key_service_msgs__msg__ServiceEventInfo(
  const service_msgs__msg__ServiceEventInfo * ros_message,
  eprosima::fastcdr::Cdr & cdr);

ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_pkg_03_services
size_t get_serialized_size_key_service_msgs__msg__ServiceEventInfo(
  const void * untyped_ros_message,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_pkg_03_services
size_t max_serialized_size_key_service_msgs__msg__ServiceEventInfo(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_pkg_03_services
const rosidl_message_type_support_t *
  ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, service_msgs, msg, ServiceEventInfo)();


using _PowerInt_Event__ros_msg_type = pkg_03_services__srv__PowerInt_Event;


ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_03_services
bool cdr_serialize_pkg_03_services__srv__PowerInt_Event(
  const pkg_03_services__srv__PowerInt_Event * ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  // Field name: info
  {
    cdr_serialize_service_msgs__msg__ServiceEventInfo(
      &ros_message->info, cdr);
  }

  // Field name: request
  {
    size_t size = ros_message->request.size;
    auto array_ptr = ros_message->request.data;
    if (size > 1) {
      fprintf(stderr, "array size exceeds upper bound\n");
      return false;
    }
    cdr << static_cast<uint32_t>(size);
    for (size_t i = 0; i < size; ++i) {
      cdr_serialize_pkg_03_services__srv__PowerInt_Request(
        &array_ptr[i], cdr);
    }
  }

  // Field name: response
  {
    size_t size = ros_message->response.size;
    auto array_ptr = ros_message->response.data;
    if (size > 1) {
      fprintf(stderr, "array size exceeds upper bound\n");
      return false;
    }
    cdr << static_cast<uint32_t>(size);
    for (size_t i = 0; i < size; ++i) {
      cdr_serialize_pkg_03_services__srv__PowerInt_Response(
        &array_ptr[i], cdr);
    }
  }

  return true;
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_03_services
bool cdr_deserialize_pkg_03_services__srv__PowerInt_Event(
  eprosima::fastcdr::Cdr & cdr,
  pkg_03_services__srv__PowerInt_Event * ros_message)
{
  // Field name: info
  {
    cdr_deserialize_service_msgs__msg__ServiceEventInfo(cdr, &ros_message->info);
  }

  // Field name: request
  {
    uint32_t cdrSize;
    cdr >> cdrSize;
    size_t size = static_cast<size_t>(cdrSize);
    if (ros_message->request.data) {
      pkg_03_services__srv__PowerInt_Request__Sequence__fini(&ros_message->request);
    }
    if (!pkg_03_services__srv__PowerInt_Request__Sequence__init(&ros_message->request, size)) {
      fprintf(stderr, "failed to create array for field 'request'");
      return false;
    }
    auto array_ptr = ros_message->request.data;
    for (size_t i = 0; i < size; ++i) {
      cdr_deserialize_pkg_03_services__srv__PowerInt_Request(cdr, &array_ptr[i]);
    }
  }

  // Field name: response
  {
    uint32_t cdrSize;
    cdr >> cdrSize;
    size_t size = static_cast<size_t>(cdrSize);
    if (ros_message->response.data) {
      pkg_03_services__srv__PowerInt_Response__Sequence__fini(&ros_message->response);
    }
    if (!pkg_03_services__srv__PowerInt_Response__Sequence__init(&ros_message->response, size)) {
      fprintf(stderr, "failed to create array for field 'response'");
      return false;
    }
    auto array_ptr = ros_message->response.data;
    for (size_t i = 0; i < size; ++i) {
      cdr_deserialize_pkg_03_services__srv__PowerInt_Response(cdr, &array_ptr[i]);
    }
  }

  return true;
}  // NOLINT(readability/fn_size)


ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_03_services
size_t get_serialized_size_pkg_03_services__srv__PowerInt_Event(
  const void * untyped_ros_message,
  size_t current_alignment)
{
  const _PowerInt_Event__ros_msg_type * ros_message = static_cast<const _PowerInt_Event__ros_msg_type *>(untyped_ros_message);
  (void)ros_message;
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  (void)padding;
  (void)wchar_size;

  // Field name: info
  current_alignment += get_serialized_size_service_msgs__msg__ServiceEventInfo(
    &(ros_message->info), current_alignment);

  // Field name: request
  {
    size_t array_size = ros_message->request.size;
    auto array_ptr = ros_message->request.data;
    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);
    for (size_t index = 0; index < array_size; ++index) {
      current_alignment += get_serialized_size_pkg_03_services__srv__PowerInt_Request(
        &array_ptr[index], current_alignment);
    }
  }

  // Field name: response
  {
    size_t array_size = ros_message->response.size;
    auto array_ptr = ros_message->response.data;
    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);
    for (size_t index = 0; index < array_size; ++index) {
      current_alignment += get_serialized_size_pkg_03_services__srv__PowerInt_Response(
        &array_ptr[index], current_alignment);
    }
  }

  return current_alignment - initial_alignment;
}


ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_03_services
size_t max_serialized_size_pkg_03_services__srv__PowerInt_Event(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment)
{
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  size_t last_member_size = 0;
  (void)last_member_size;
  (void)padding;
  (void)wchar_size;

  full_bounded = true;
  is_plain = true;

  // Field name: info
  {
    size_t array_size = 1;
    last_member_size = 0;
    for (size_t index = 0; index < array_size; ++index) {
      bool inner_full_bounded;
      bool inner_is_plain;
      size_t inner_size;
      inner_size =
        max_serialized_size_service_msgs__msg__ServiceEventInfo(
        inner_full_bounded, inner_is_plain, current_alignment);
      last_member_size += inner_size;
      current_alignment += inner_size;
      full_bounded &= inner_full_bounded;
      is_plain &= inner_is_plain;
    }
  }

  // Field name: request
  {
    size_t array_size = 1;
    is_plain = false;
    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);
    last_member_size = 0;
    for (size_t index = 0; index < array_size; ++index) {
      bool inner_full_bounded;
      bool inner_is_plain;
      size_t inner_size;
      inner_size =
        max_serialized_size_pkg_03_services__srv__PowerInt_Request(
        inner_full_bounded, inner_is_plain, current_alignment);
      last_member_size += inner_size;
      current_alignment += inner_size;
      full_bounded &= inner_full_bounded;
      is_plain &= inner_is_plain;
    }
  }

  // Field name: response
  {
    size_t array_size = 1;
    is_plain = false;
    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);
    last_member_size = 0;
    for (size_t index = 0; index < array_size; ++index) {
      bool inner_full_bounded;
      bool inner_is_plain;
      size_t inner_size;
      inner_size =
        max_serialized_size_pkg_03_services__srv__PowerInt_Response(
        inner_full_bounded, inner_is_plain, current_alignment);
      last_member_size += inner_size;
      current_alignment += inner_size;
      full_bounded &= inner_full_bounded;
      is_plain &= inner_is_plain;
    }
  }


  size_t ret_val = current_alignment - initial_alignment;
  if (is_plain) {
    // All members are plain, and type is not empty.
    // We still need to check that the in-memory alignment
    // is the same as the CDR mandated alignment.
    using DataType = pkg_03_services__srv__PowerInt_Event;
    is_plain =
      (
      offsetof(DataType, response) +
      last_member_size
      ) == ret_val;
  }
  return ret_val;
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_03_services
bool cdr_serialize_key_pkg_03_services__srv__PowerInt_Event(
  const pkg_03_services__srv__PowerInt_Event * ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  // Field name: info
  {
    cdr_serialize_key_service_msgs__msg__ServiceEventInfo(
      &ros_message->info, cdr);
  }

  // Field name: request
  {
    size_t size = ros_message->request.size;
    auto array_ptr = ros_message->request.data;
    if (size > 1) {
      fprintf(stderr, "array size exceeds upper bound\n");
      return false;
    }
    cdr << static_cast<uint32_t>(size);
    for (size_t i = 0; i < size; ++i) {
      cdr_serialize_key_pkg_03_services__srv__PowerInt_Request(
        &array_ptr[i], cdr);
    }
  }

  // Field name: response
  {
    size_t size = ros_message->response.size;
    auto array_ptr = ros_message->response.data;
    if (size > 1) {
      fprintf(stderr, "array size exceeds upper bound\n");
      return false;
    }
    cdr << static_cast<uint32_t>(size);
    for (size_t i = 0; i < size; ++i) {
      cdr_serialize_key_pkg_03_services__srv__PowerInt_Response(
        &array_ptr[i], cdr);
    }
  }

  return true;
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_03_services
size_t get_serialized_size_key_pkg_03_services__srv__PowerInt_Event(
  const void * untyped_ros_message,
  size_t current_alignment)
{
  const _PowerInt_Event__ros_msg_type * ros_message = static_cast<const _PowerInt_Event__ros_msg_type *>(untyped_ros_message);
  (void)ros_message;

  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  (void)padding;
  (void)wchar_size;

  // Field name: info
  current_alignment += get_serialized_size_key_service_msgs__msg__ServiceEventInfo(
    &(ros_message->info), current_alignment);

  // Field name: request
  {
    size_t array_size = ros_message->request.size;
    auto array_ptr = ros_message->request.data;
    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);
    for (size_t index = 0; index < array_size; ++index) {
      current_alignment += get_serialized_size_key_pkg_03_services__srv__PowerInt_Request(
        &array_ptr[index], current_alignment);
    }
  }

  // Field name: response
  {
    size_t array_size = ros_message->response.size;
    auto array_ptr = ros_message->response.data;
    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);
    for (size_t index = 0; index < array_size; ++index) {
      current_alignment += get_serialized_size_key_pkg_03_services__srv__PowerInt_Response(
        &array_ptr[index], current_alignment);
    }
  }

  return current_alignment - initial_alignment;
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_03_services
size_t max_serialized_size_key_pkg_03_services__srv__PowerInt_Event(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment)
{
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  size_t last_member_size = 0;
  (void)last_member_size;
  (void)padding;
  (void)wchar_size;

  full_bounded = true;
  is_plain = true;
  // Field name: info
  {
    size_t array_size = 1;
    last_member_size = 0;
    for (size_t index = 0; index < array_size; ++index) {
      bool inner_full_bounded;
      bool inner_is_plain;
      size_t inner_size;
      inner_size =
        max_serialized_size_key_service_msgs__msg__ServiceEventInfo(
        inner_full_bounded, inner_is_plain, current_alignment);
      last_member_size += inner_size;
      current_alignment += inner_size;
      full_bounded &= inner_full_bounded;
      is_plain &= inner_is_plain;
    }
  }

  // Field name: request
  {
    size_t array_size = 1;
    is_plain = false;
    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);
    last_member_size = 0;
    for (size_t index = 0; index < array_size; ++index) {
      bool inner_full_bounded;
      bool inner_is_plain;
      size_t inner_size;
      inner_size =
        max_serialized_size_key_pkg_03_services__srv__PowerInt_Request(
        inner_full_bounded, inner_is_plain, current_alignment);
      last_member_size += inner_size;
      current_alignment += inner_size;
      full_bounded &= inner_full_bounded;
      is_plain &= inner_is_plain;
    }
  }

  // Field name: response
  {
    size_t array_size = 1;
    is_plain = false;
    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);
    last_member_size = 0;
    for (size_t index = 0; index < array_size; ++index) {
      bool inner_full_bounded;
      bool inner_is_plain;
      size_t inner_size;
      inner_size =
        max_serialized_size_key_pkg_03_services__srv__PowerInt_Response(
        inner_full_bounded, inner_is_plain, current_alignment);
      last_member_size += inner_size;
      current_alignment += inner_size;
      full_bounded &= inner_full_bounded;
      is_plain &= inner_is_plain;
    }
  }

  size_t ret_val = current_alignment - initial_alignment;
  if (is_plain) {
    // All members are plain, and type is not empty.
    // We still need to check that the in-memory alignment
    // is the same as the CDR mandated alignment.
    using DataType = pkg_03_services__srv__PowerInt_Event;
    is_plain =
      (
      offsetof(DataType, response) +
      last_member_size
      ) == ret_val;
  }
  return ret_val;
}


static bool _PowerInt_Event__cdr_serialize(
  const void * untyped_ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  const pkg_03_services__srv__PowerInt_Event * ros_message = static_cast<const pkg_03_services__srv__PowerInt_Event *>(untyped_ros_message);
  (void)ros_message;
  return cdr_serialize_pkg_03_services__srv__PowerInt_Event(ros_message, cdr);
}

static bool _PowerInt_Event__cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  void * untyped_ros_message)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  pkg_03_services__srv__PowerInt_Event * ros_message = static_cast<pkg_03_services__srv__PowerInt_Event *>(untyped_ros_message);
  (void)ros_message;
  return cdr_deserialize_pkg_03_services__srv__PowerInt_Event(cdr, ros_message);
}

static uint32_t _PowerInt_Event__get_serialized_size(const void * untyped_ros_message)
{
  return static_cast<uint32_t>(
    get_serialized_size_pkg_03_services__srv__PowerInt_Event(
      untyped_ros_message, 0));
}

static size_t _PowerInt_Event__max_serialized_size(char & bounds_info)
{
  bool full_bounded;
  bool is_plain;
  size_t ret_val;

  ret_val = max_serialized_size_pkg_03_services__srv__PowerInt_Event(
    full_bounded, is_plain, 0);

  bounds_info =
    is_plain ? ROSIDL_TYPESUPPORT_FASTRTPS_PLAIN_TYPE :
    full_bounded ? ROSIDL_TYPESUPPORT_FASTRTPS_BOUNDED_TYPE : ROSIDL_TYPESUPPORT_FASTRTPS_UNBOUNDED_TYPE;
  return ret_val;
}


static message_type_support_callbacks_t __callbacks_PowerInt_Event = {
  "pkg_03_services::srv",
  "PowerInt_Event",
  _PowerInt_Event__cdr_serialize,
  _PowerInt_Event__cdr_deserialize,
  _PowerInt_Event__get_serialized_size,
  _PowerInt_Event__max_serialized_size,
  nullptr
};

static rosidl_message_type_support_t _PowerInt_Event__type_support = {
  rosidl_typesupport_fastrtps_c__identifier,
  &__callbacks_PowerInt_Event,
  get_message_typesupport_handle_function,
  &pkg_03_services__srv__PowerInt_Event__get_type_hash,
  &pkg_03_services__srv__PowerInt_Event__get_type_description,
  &pkg_03_services__srv__PowerInt_Event__get_type_description_sources,
};

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, pkg_03_services, srv, PowerInt_Event)() {
  return &_PowerInt_Event__type_support;
}

#if defined(__cplusplus)
}
#endif

#include "rosidl_typesupport_fastrtps_cpp/service_type_support.h"
#include "rosidl_typesupport_cpp/service_type_support.hpp"
// already included above
// #include "rosidl_typesupport_fastrtps_c/identifier.h"
// already included above
// #include "pkg_03_services/msg/rosidl_typesupport_fastrtps_c__visibility_control.h"
#include "pkg_03_services/srv/power_int.h"

#if defined(__cplusplus)
extern "C"
{
#endif

static service_type_support_callbacks_t PowerInt__callbacks = {
  "pkg_03_services::srv",
  "PowerInt",
  ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, pkg_03_services, srv, PowerInt_Request)(),
  ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, pkg_03_services, srv, PowerInt_Response)(),
};

static rosidl_service_type_support_t PowerInt__handle = {
  rosidl_typesupport_fastrtps_c__identifier,
  &PowerInt__callbacks,
  get_service_typesupport_handle_function,
  &_PowerInt_Request__type_support,
  &_PowerInt_Response__type_support,
  &_PowerInt_Event__type_support,
  ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_CREATE_EVENT_MESSAGE_SYMBOL_NAME(
    rosidl_typesupport_c,
    pkg_03_services,
    srv,
    PowerInt
  ),
  ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_DESTROY_EVENT_MESSAGE_SYMBOL_NAME(
    rosidl_typesupport_c,
    pkg_03_services,
    srv,
    PowerInt
  ),
  &pkg_03_services__srv__PowerInt__get_type_hash,
  &pkg_03_services__srv__PowerInt__get_type_description,
  &pkg_03_services__srv__PowerInt__get_type_description_sources,
};

const rosidl_service_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, pkg_03_services, srv, PowerInt)() {
  return &PowerInt__handle;
}

#if defined(__cplusplus)
}
#endif
