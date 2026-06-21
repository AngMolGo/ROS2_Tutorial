// generated from rosidl_typesupport_fastrtps_cpp/resource/idl__rosidl_typesupport_fastrtps_cpp.hpp.em
// with input from pkg_04_msgs:msg/Promedio.idl
// generated code does not contain a copyright notice

#ifndef PKG_04_MSGS__MSG__DETAIL__PROMEDIO__ROSIDL_TYPESUPPORT_FASTRTPS_CPP_HPP_
#define PKG_04_MSGS__MSG__DETAIL__PROMEDIO__ROSIDL_TYPESUPPORT_FASTRTPS_CPP_HPP_

#include <cstddef>
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_typesupport_interface/macros.h"
#include "pkg_04_msgs/msg/rosidl_typesupport_fastrtps_cpp__visibility_control.h"
#include "pkg_04_msgs/msg/detail/promedio__struct.hpp"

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

#include "fastcdr/Cdr.h"

namespace pkg_04_msgs
{

namespace msg
{

namespace typesupport_fastrtps_cpp
{

bool
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_pkg_04_msgs
cdr_serialize(
  const pkg_04_msgs::msg::Promedio & ros_message,
  eprosima::fastcdr::Cdr & cdr);

bool
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_pkg_04_msgs
cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  pkg_04_msgs::msg::Promedio & ros_message);

size_t
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_pkg_04_msgs
get_serialized_size(
  const pkg_04_msgs::msg::Promedio & ros_message,
  size_t current_alignment);

size_t
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_pkg_04_msgs
max_serialized_size_Promedio(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);

bool
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_pkg_04_msgs
cdr_serialize_key(
  const pkg_04_msgs::msg::Promedio & ros_message,
  eprosima::fastcdr::Cdr &);

size_t
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_pkg_04_msgs
get_serialized_size_key(
  const pkg_04_msgs::msg::Promedio & ros_message,
  size_t current_alignment);

size_t
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_pkg_04_msgs
max_serialized_size_key_Promedio(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);

}  // namespace typesupport_fastrtps_cpp

}  // namespace msg

}  // namespace pkg_04_msgs

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_pkg_04_msgs
const rosidl_message_type_support_t *
  ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, pkg_04_msgs, msg, Promedio)();

#ifdef __cplusplus
}
#endif

#endif  // PKG_04_MSGS__MSG__DETAIL__PROMEDIO__ROSIDL_TYPESUPPORT_FASTRTPS_CPP_HPP_
