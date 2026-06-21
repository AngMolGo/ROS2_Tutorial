// generated from rosidl_typesupport_fastrtps_c/resource/idl__rosidl_typesupport_fastrtps_c.h.em
// with input from pkg_04_msgs:msg/Promedio.idl
// generated code does not contain a copyright notice
#ifndef PKG_04_MSGS__MSG__DETAIL__PROMEDIO__ROSIDL_TYPESUPPORT_FASTRTPS_C_H_
#define PKG_04_MSGS__MSG__DETAIL__PROMEDIO__ROSIDL_TYPESUPPORT_FASTRTPS_C_H_


#include <stddef.h>
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_typesupport_interface/macros.h"
#include "pkg_04_msgs/msg/rosidl_typesupport_fastrtps_c__visibility_control.h"
#include "pkg_04_msgs/msg/detail/promedio__struct.h"
#include "fastcdr/Cdr.h"

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_04_msgs
bool cdr_serialize_pkg_04_msgs__msg__Promedio(
  const pkg_04_msgs__msg__Promedio * ros_message,
  eprosima::fastcdr::Cdr & cdr);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_04_msgs
bool cdr_deserialize_pkg_04_msgs__msg__Promedio(
  eprosima::fastcdr::Cdr &,
  pkg_04_msgs__msg__Promedio * ros_message);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_04_msgs
size_t get_serialized_size_pkg_04_msgs__msg__Promedio(
  const void * untyped_ros_message,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_04_msgs
size_t max_serialized_size_pkg_04_msgs__msg__Promedio(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_04_msgs
bool cdr_serialize_key_pkg_04_msgs__msg__Promedio(
  const pkg_04_msgs__msg__Promedio * ros_message,
  eprosima::fastcdr::Cdr & cdr);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_04_msgs
size_t get_serialized_size_key_pkg_04_msgs__msg__Promedio(
  const void * untyped_ros_message,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_04_msgs
size_t max_serialized_size_key_pkg_04_msgs__msg__Promedio(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_pkg_04_msgs
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, pkg_04_msgs, msg, Promedio)();

#ifdef __cplusplus
}
#endif

#endif  // PKG_04_MSGS__MSG__DETAIL__PROMEDIO__ROSIDL_TYPESUPPORT_FASTRTPS_C_H_
