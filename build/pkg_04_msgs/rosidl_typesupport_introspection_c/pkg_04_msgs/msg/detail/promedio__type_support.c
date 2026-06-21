// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from pkg_04_msgs:msg/Promedio.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "pkg_04_msgs/msg/detail/promedio__rosidl_typesupport_introspection_c.h"
#include "pkg_04_msgs/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "pkg_04_msgs/msg/detail/promedio__functions.h"
#include "pkg_04_msgs/msg/detail/promedio__struct.h"


// Include directives for member types
// Member `msg`
#include "rosidl_runtime_c/string_functions.h"
// Member `enteros`
#include "rosidl_runtime_c/primitives_sequence_functions.h"

#ifdef __cplusplus
extern "C"
{
#endif

void pkg_04_msgs__msg__Promedio__rosidl_typesupport_introspection_c__Promedio_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  pkg_04_msgs__msg__Promedio__init(message_memory);
}

void pkg_04_msgs__msg__Promedio__rosidl_typesupport_introspection_c__Promedio_fini_function(void * message_memory)
{
  pkg_04_msgs__msg__Promedio__fini(message_memory);
}

size_t pkg_04_msgs__msg__Promedio__rosidl_typesupport_introspection_c__size_function__Promedio__enteros(
  const void * untyped_member)
{
  const rosidl_runtime_c__int32__Sequence * member =
    (const rosidl_runtime_c__int32__Sequence *)(untyped_member);
  return member->size;
}

const void * pkg_04_msgs__msg__Promedio__rosidl_typesupport_introspection_c__get_const_function__Promedio__enteros(
  const void * untyped_member, size_t index)
{
  const rosidl_runtime_c__int32__Sequence * member =
    (const rosidl_runtime_c__int32__Sequence *)(untyped_member);
  return &member->data[index];
}

void * pkg_04_msgs__msg__Promedio__rosidl_typesupport_introspection_c__get_function__Promedio__enteros(
  void * untyped_member, size_t index)
{
  rosidl_runtime_c__int32__Sequence * member =
    (rosidl_runtime_c__int32__Sequence *)(untyped_member);
  return &member->data[index];
}

void pkg_04_msgs__msg__Promedio__rosidl_typesupport_introspection_c__fetch_function__Promedio__enteros(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const int32_t * item =
    ((const int32_t *)
    pkg_04_msgs__msg__Promedio__rosidl_typesupport_introspection_c__get_const_function__Promedio__enteros(untyped_member, index));
  int32_t * value =
    (int32_t *)(untyped_value);
  *value = *item;
}

void pkg_04_msgs__msg__Promedio__rosidl_typesupport_introspection_c__assign_function__Promedio__enteros(
  void * untyped_member, size_t index, const void * untyped_value)
{
  int32_t * item =
    ((int32_t *)
    pkg_04_msgs__msg__Promedio__rosidl_typesupport_introspection_c__get_function__Promedio__enteros(untyped_member, index));
  const int32_t * value =
    (const int32_t *)(untyped_value);
  *item = *value;
}

bool pkg_04_msgs__msg__Promedio__rosidl_typesupport_introspection_c__resize_function__Promedio__enteros(
  void * untyped_member, size_t size)
{
  rosidl_runtime_c__int32__Sequence * member =
    (rosidl_runtime_c__int32__Sequence *)(untyped_member);
  rosidl_runtime_c__int32__Sequence__fini(member);
  return rosidl_runtime_c__int32__Sequence__init(member, size);
}

static rosidl_typesupport_introspection_c__MessageMember pkg_04_msgs__msg__Promedio__rosidl_typesupport_introspection_c__Promedio_message_member_array[3] = {
  {
    "promedio",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(pkg_04_msgs__msg__Promedio, promedio),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "msg",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(pkg_04_msgs__msg__Promedio, msg),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "enteros",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_INT32,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is key
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(pkg_04_msgs__msg__Promedio, enteros),  // bytes offset in struct
    NULL,  // default value
    pkg_04_msgs__msg__Promedio__rosidl_typesupport_introspection_c__size_function__Promedio__enteros,  // size() function pointer
    pkg_04_msgs__msg__Promedio__rosidl_typesupport_introspection_c__get_const_function__Promedio__enteros,  // get_const(index) function pointer
    pkg_04_msgs__msg__Promedio__rosidl_typesupport_introspection_c__get_function__Promedio__enteros,  // get(index) function pointer
    pkg_04_msgs__msg__Promedio__rosidl_typesupport_introspection_c__fetch_function__Promedio__enteros,  // fetch(index, &value) function pointer
    pkg_04_msgs__msg__Promedio__rosidl_typesupport_introspection_c__assign_function__Promedio__enteros,  // assign(index, value) function pointer
    pkg_04_msgs__msg__Promedio__rosidl_typesupport_introspection_c__resize_function__Promedio__enteros  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers pkg_04_msgs__msg__Promedio__rosidl_typesupport_introspection_c__Promedio_message_members = {
  "pkg_04_msgs__msg",  // message namespace
  "Promedio",  // message name
  3,  // number of fields
  sizeof(pkg_04_msgs__msg__Promedio),
  false,  // has_any_key_member_
  pkg_04_msgs__msg__Promedio__rosidl_typesupport_introspection_c__Promedio_message_member_array,  // message members
  pkg_04_msgs__msg__Promedio__rosidl_typesupport_introspection_c__Promedio_init_function,  // function to initialize message memory (memory has to be allocated)
  pkg_04_msgs__msg__Promedio__rosidl_typesupport_introspection_c__Promedio_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t pkg_04_msgs__msg__Promedio__rosidl_typesupport_introspection_c__Promedio_message_type_support_handle = {
  0,
  &pkg_04_msgs__msg__Promedio__rosidl_typesupport_introspection_c__Promedio_message_members,
  get_message_typesupport_handle_function,
  &pkg_04_msgs__msg__Promedio__get_type_hash,
  &pkg_04_msgs__msg__Promedio__get_type_description,
  &pkg_04_msgs__msg__Promedio__get_type_description_sources,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_pkg_04_msgs
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, pkg_04_msgs, msg, Promedio)() {
  if (!pkg_04_msgs__msg__Promedio__rosidl_typesupport_introspection_c__Promedio_message_type_support_handle.typesupport_identifier) {
    pkg_04_msgs__msg__Promedio__rosidl_typesupport_introspection_c__Promedio_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &pkg_04_msgs__msg__Promedio__rosidl_typesupport_introspection_c__Promedio_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif
