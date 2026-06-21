// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from pkg_04_msgs:msg/Promedio.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "pkg_04_msgs/msg/promedio.h"


#ifndef PKG_04_MSGS__MSG__DETAIL__PROMEDIO__STRUCT_H_
#define PKG_04_MSGS__MSG__DETAIL__PROMEDIO__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Constants defined in the message

// Include directives for member types
// Member 'msg'
#include "rosidl_runtime_c/string.h"
// Member 'enteros'
#include "rosidl_runtime_c/primitives_sequence.h"

/// Struct defined in msg/Promedio in the package pkg_04_msgs.
typedef struct pkg_04_msgs__msg__Promedio
{
  float promedio;
  rosidl_runtime_c__String msg;
  rosidl_runtime_c__int32__Sequence enteros;
} pkg_04_msgs__msg__Promedio;

// Struct for a sequence of pkg_04_msgs__msg__Promedio.
typedef struct pkg_04_msgs__msg__Promedio__Sequence
{
  pkg_04_msgs__msg__Promedio * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} pkg_04_msgs__msg__Promedio__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // PKG_04_MSGS__MSG__DETAIL__PROMEDIO__STRUCT_H_
