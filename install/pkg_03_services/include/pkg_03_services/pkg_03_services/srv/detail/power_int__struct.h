// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from pkg_03_services:srv/PowerInt.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "pkg_03_services/srv/power_int.h"


#ifndef PKG_03_SERVICES__SRV__DETAIL__POWER_INT__STRUCT_H_
#define PKG_03_SERVICES__SRV__DETAIL__POWER_INT__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Struct defined in srv/PowerInt in the package pkg_03_services.
typedef struct pkg_03_services__srv__PowerInt_Request
{
  uint64_t base;
  uint64_t exponent;
} pkg_03_services__srv__PowerInt_Request;

// Struct for a sequence of pkg_03_services__srv__PowerInt_Request.
typedef struct pkg_03_services__srv__PowerInt_Request__Sequence
{
  pkg_03_services__srv__PowerInt_Request * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} pkg_03_services__srv__PowerInt_Request__Sequence;

// Constants defined in the message

/// Struct defined in srv/PowerInt in the package pkg_03_services.
typedef struct pkg_03_services__srv__PowerInt_Response
{
  uint64_t result;
} pkg_03_services__srv__PowerInt_Response;

// Struct for a sequence of pkg_03_services__srv__PowerInt_Response.
typedef struct pkg_03_services__srv__PowerInt_Response__Sequence
{
  pkg_03_services__srv__PowerInt_Response * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} pkg_03_services__srv__PowerInt_Response__Sequence;

// Constants defined in the message

// Include directives for member types
// Member 'info'
#include "service_msgs/msg/detail/service_event_info__struct.h"

// constants for array fields with an upper bound
// request
enum
{
  pkg_03_services__srv__PowerInt_Event__request__MAX_SIZE = 1
};
// response
enum
{
  pkg_03_services__srv__PowerInt_Event__response__MAX_SIZE = 1
};

/// Struct defined in srv/PowerInt in the package pkg_03_services.
typedef struct pkg_03_services__srv__PowerInt_Event
{
  service_msgs__msg__ServiceEventInfo info;
  pkg_03_services__srv__PowerInt_Request__Sequence request;
  pkg_03_services__srv__PowerInt_Response__Sequence response;
} pkg_03_services__srv__PowerInt_Event;

// Struct for a sequence of pkg_03_services__srv__PowerInt_Event.
typedef struct pkg_03_services__srv__PowerInt_Event__Sequence
{
  pkg_03_services__srv__PowerInt_Event * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} pkg_03_services__srv__PowerInt_Event__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // PKG_03_SERVICES__SRV__DETAIL__POWER_INT__STRUCT_H_
