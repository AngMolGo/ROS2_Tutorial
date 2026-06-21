// generated from rosidl_generator_c/resource/idl__description.c.em
// with input from pkg_04_msgs:msg/Promedio.idl
// generated code does not contain a copyright notice

#include "pkg_04_msgs/msg/detail/promedio__functions.h"

ROSIDL_GENERATOR_C_PUBLIC_pkg_04_msgs
const rosidl_type_hash_t *
pkg_04_msgs__msg__Promedio__get_type_hash(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_type_hash_t hash = {1, {
      0x25, 0x93, 0xf0, 0x75, 0xc6, 0xf4, 0xc4, 0xa7,
      0x7e, 0xfe, 0x75, 0x48, 0xf6, 0x29, 0x64, 0xcc,
      0xcb, 0xd3, 0xdd, 0x6f, 0xe7, 0xa6, 0x74, 0xd0,
      0xf4, 0x8d, 0xa4, 0x3d, 0x6d, 0x4c, 0x67, 0xb6,
    }};
  return &hash;
}

#include <assert.h>
#include <string.h>

// Include directives for referenced types

// Hashes for external referenced types
#ifndef NDEBUG
#endif

static char pkg_04_msgs__msg__Promedio__TYPE_NAME[] = "pkg_04_msgs/msg/Promedio";

// Define type names, field names, and default values
static char pkg_04_msgs__msg__Promedio__FIELD_NAME__promedio[] = "promedio";
static char pkg_04_msgs__msg__Promedio__FIELD_NAME__msg[] = "msg";
static char pkg_04_msgs__msg__Promedio__FIELD_NAME__enteros[] = "enteros";

static rosidl_runtime_c__type_description__Field pkg_04_msgs__msg__Promedio__FIELDS[] = {
  {
    {pkg_04_msgs__msg__Promedio__FIELD_NAME__promedio, 8, 8},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_FLOAT,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {pkg_04_msgs__msg__Promedio__FIELD_NAME__msg, 3, 3},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {pkg_04_msgs__msg__Promedio__FIELD_NAME__enteros, 7, 7},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_INT32_UNBOUNDED_SEQUENCE,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
};

const rosidl_runtime_c__type_description__TypeDescription *
pkg_04_msgs__msg__Promedio__get_type_description(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static bool constructed = false;
  static const rosidl_runtime_c__type_description__TypeDescription description = {
    {
      {pkg_04_msgs__msg__Promedio__TYPE_NAME, 24, 24},
      {pkg_04_msgs__msg__Promedio__FIELDS, 3, 3},
    },
    {NULL, 0, 0},
  };
  if (!constructed) {
    constructed = true;
  }
  return &description;
}

static char toplevel_type_raw_source[] =
  "float32 promedio\n"
  "string  msg\n"
  "int32[] enteros";

static char msg_encoding[] = "msg";

// Define all individual source functions

const rosidl_runtime_c__type_description__TypeSource *
pkg_04_msgs__msg__Promedio__get_individual_type_description_source(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static const rosidl_runtime_c__type_description__TypeSource source = {
    {pkg_04_msgs__msg__Promedio__TYPE_NAME, 24, 24},
    {msg_encoding, 3, 3},
    {toplevel_type_raw_source, 44, 44},
  };
  return &source;
}

const rosidl_runtime_c__type_description__TypeSource__Sequence *
pkg_04_msgs__msg__Promedio__get_type_description_sources(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_runtime_c__type_description__TypeSource sources[1];
  static const rosidl_runtime_c__type_description__TypeSource__Sequence source_sequence = {sources, 1, 1};
  static bool constructed = false;
  if (!constructed) {
    sources[0] = *pkg_04_msgs__msg__Promedio__get_individual_type_description_source(NULL),
    constructed = true;
  }
  return &source_sequence;
}
