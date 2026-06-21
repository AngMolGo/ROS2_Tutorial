// generated from rosidl_typesupport_c/resource/idl__type_support.cpp.em
// with input from pkg_03_services:srv/PowerInt.idl
// generated code does not contain a copyright notice

#include "cstddef"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "pkg_03_services/srv/detail/power_int__struct.h"
#include "pkg_03_services/srv/detail/power_int__type_support.h"
#include "pkg_03_services/srv/detail/power_int__functions.h"
#include "rosidl_typesupport_c/identifier.h"
#include "rosidl_typesupport_c/message_type_support_dispatch.h"
#include "rosidl_typesupport_c/type_support_map.h"
#include "rosidl_typesupport_c/visibility_control.h"
#include "rosidl_typesupport_interface/macros.h"

namespace pkg_03_services
{

namespace srv
{

namespace rosidl_typesupport_c
{

typedef struct _PowerInt_Request_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _PowerInt_Request_type_support_ids_t;

static const _PowerInt_Request_type_support_ids_t _PowerInt_Request_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_c",  // ::rosidl_typesupport_fastrtps_c::typesupport_identifier,
    "rosidl_typesupport_introspection_c",  // ::rosidl_typesupport_introspection_c::typesupport_identifier,
  }
};

typedef struct _PowerInt_Request_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _PowerInt_Request_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _PowerInt_Request_type_support_symbol_names_t _PowerInt_Request_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, pkg_03_services, srv, PowerInt_Request)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, pkg_03_services, srv, PowerInt_Request)),
  }
};

typedef struct _PowerInt_Request_type_support_data_t
{
  void * data[2];
} _PowerInt_Request_type_support_data_t;

static _PowerInt_Request_type_support_data_t _PowerInt_Request_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _PowerInt_Request_message_typesupport_map = {
  2,
  "pkg_03_services",
  &_PowerInt_Request_message_typesupport_ids.typesupport_identifier[0],
  &_PowerInt_Request_message_typesupport_symbol_names.symbol_name[0],
  &_PowerInt_Request_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t PowerInt_Request_message_type_support_handle = {
  rosidl_typesupport_c__typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_PowerInt_Request_message_typesupport_map),
  rosidl_typesupport_c__get_message_typesupport_handle_function,
  &pkg_03_services__srv__PowerInt_Request__get_type_hash,
  &pkg_03_services__srv__PowerInt_Request__get_type_description,
  &pkg_03_services__srv__PowerInt_Request__get_type_description_sources,
};

}  // namespace rosidl_typesupport_c

}  // namespace srv

}  // namespace pkg_03_services

#ifdef __cplusplus
extern "C"
{
#endif

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_c, pkg_03_services, srv, PowerInt_Request)() {
  return &::pkg_03_services::srv::rosidl_typesupport_c::PowerInt_Request_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif

// already included above
// #include "cstddef"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "pkg_03_services/srv/detail/power_int__struct.h"
// already included above
// #include "pkg_03_services/srv/detail/power_int__type_support.h"
// already included above
// #include "pkg_03_services/srv/detail/power_int__functions.h"
// already included above
// #include "rosidl_typesupport_c/identifier.h"
// already included above
// #include "rosidl_typesupport_c/message_type_support_dispatch.h"
// already included above
// #include "rosidl_typesupport_c/type_support_map.h"
// already included above
// #include "rosidl_typesupport_c/visibility_control.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"

namespace pkg_03_services
{

namespace srv
{

namespace rosidl_typesupport_c
{

typedef struct _PowerInt_Response_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _PowerInt_Response_type_support_ids_t;

static const _PowerInt_Response_type_support_ids_t _PowerInt_Response_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_c",  // ::rosidl_typesupport_fastrtps_c::typesupport_identifier,
    "rosidl_typesupport_introspection_c",  // ::rosidl_typesupport_introspection_c::typesupport_identifier,
  }
};

typedef struct _PowerInt_Response_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _PowerInt_Response_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _PowerInt_Response_type_support_symbol_names_t _PowerInt_Response_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, pkg_03_services, srv, PowerInt_Response)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, pkg_03_services, srv, PowerInt_Response)),
  }
};

typedef struct _PowerInt_Response_type_support_data_t
{
  void * data[2];
} _PowerInt_Response_type_support_data_t;

static _PowerInt_Response_type_support_data_t _PowerInt_Response_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _PowerInt_Response_message_typesupport_map = {
  2,
  "pkg_03_services",
  &_PowerInt_Response_message_typesupport_ids.typesupport_identifier[0],
  &_PowerInt_Response_message_typesupport_symbol_names.symbol_name[0],
  &_PowerInt_Response_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t PowerInt_Response_message_type_support_handle = {
  rosidl_typesupport_c__typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_PowerInt_Response_message_typesupport_map),
  rosidl_typesupport_c__get_message_typesupport_handle_function,
  &pkg_03_services__srv__PowerInt_Response__get_type_hash,
  &pkg_03_services__srv__PowerInt_Response__get_type_description,
  &pkg_03_services__srv__PowerInt_Response__get_type_description_sources,
};

}  // namespace rosidl_typesupport_c

}  // namespace srv

}  // namespace pkg_03_services

#ifdef __cplusplus
extern "C"
{
#endif

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_c, pkg_03_services, srv, PowerInt_Response)() {
  return &::pkg_03_services::srv::rosidl_typesupport_c::PowerInt_Response_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif

// already included above
// #include "cstddef"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "pkg_03_services/srv/detail/power_int__struct.h"
// already included above
// #include "pkg_03_services/srv/detail/power_int__type_support.h"
// already included above
// #include "pkg_03_services/srv/detail/power_int__functions.h"
// already included above
// #include "rosidl_typesupport_c/identifier.h"
// already included above
// #include "rosidl_typesupport_c/message_type_support_dispatch.h"
// already included above
// #include "rosidl_typesupport_c/type_support_map.h"
// already included above
// #include "rosidl_typesupport_c/visibility_control.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"

namespace pkg_03_services
{

namespace srv
{

namespace rosidl_typesupport_c
{

typedef struct _PowerInt_Event_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _PowerInt_Event_type_support_ids_t;

static const _PowerInt_Event_type_support_ids_t _PowerInt_Event_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_c",  // ::rosidl_typesupport_fastrtps_c::typesupport_identifier,
    "rosidl_typesupport_introspection_c",  // ::rosidl_typesupport_introspection_c::typesupport_identifier,
  }
};

typedef struct _PowerInt_Event_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _PowerInt_Event_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _PowerInt_Event_type_support_symbol_names_t _PowerInt_Event_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, pkg_03_services, srv, PowerInt_Event)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, pkg_03_services, srv, PowerInt_Event)),
  }
};

typedef struct _PowerInt_Event_type_support_data_t
{
  void * data[2];
} _PowerInt_Event_type_support_data_t;

static _PowerInt_Event_type_support_data_t _PowerInt_Event_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _PowerInt_Event_message_typesupport_map = {
  2,
  "pkg_03_services",
  &_PowerInt_Event_message_typesupport_ids.typesupport_identifier[0],
  &_PowerInt_Event_message_typesupport_symbol_names.symbol_name[0],
  &_PowerInt_Event_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t PowerInt_Event_message_type_support_handle = {
  rosidl_typesupport_c__typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_PowerInt_Event_message_typesupport_map),
  rosidl_typesupport_c__get_message_typesupport_handle_function,
  &pkg_03_services__srv__PowerInt_Event__get_type_hash,
  &pkg_03_services__srv__PowerInt_Event__get_type_description,
  &pkg_03_services__srv__PowerInt_Event__get_type_description_sources,
};

}  // namespace rosidl_typesupport_c

}  // namespace srv

}  // namespace pkg_03_services

#ifdef __cplusplus
extern "C"
{
#endif

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_c, pkg_03_services, srv, PowerInt_Event)() {
  return &::pkg_03_services::srv::rosidl_typesupport_c::PowerInt_Event_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif

// already included above
// #include "cstddef"
#include "rosidl_runtime_c/service_type_support_struct.h"
// already included above
// #include "pkg_03_services/srv/detail/power_int__type_support.h"
// already included above
// #include "rosidl_typesupport_c/identifier.h"
#include "rosidl_typesupport_c/service_type_support_dispatch.h"
// already included above
// #include "rosidl_typesupport_c/type_support_map.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"
#include "service_msgs/msg/service_event_info.h"
#include "builtin_interfaces/msg/time.h"

namespace pkg_03_services
{

namespace srv
{

namespace rosidl_typesupport_c
{
typedef struct _PowerInt_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _PowerInt_type_support_ids_t;

static const _PowerInt_type_support_ids_t _PowerInt_service_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_c",  // ::rosidl_typesupport_fastrtps_c::typesupport_identifier,
    "rosidl_typesupport_introspection_c",  // ::rosidl_typesupport_introspection_c::typesupport_identifier,
  }
};

typedef struct _PowerInt_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _PowerInt_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _PowerInt_type_support_symbol_names_t _PowerInt_service_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, pkg_03_services, srv, PowerInt)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_introspection_c, pkg_03_services, srv, PowerInt)),
  }
};

typedef struct _PowerInt_type_support_data_t
{
  void * data[2];
} _PowerInt_type_support_data_t;

static _PowerInt_type_support_data_t _PowerInt_service_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _PowerInt_service_typesupport_map = {
  2,
  "pkg_03_services",
  &_PowerInt_service_typesupport_ids.typesupport_identifier[0],
  &_PowerInt_service_typesupport_symbol_names.symbol_name[0],
  &_PowerInt_service_typesupport_data.data[0],
};

static const rosidl_service_type_support_t PowerInt_service_type_support_handle = {
  rosidl_typesupport_c__typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_PowerInt_service_typesupport_map),
  rosidl_typesupport_c__get_service_typesupport_handle_function,
  &PowerInt_Request_message_type_support_handle,
  &PowerInt_Response_message_type_support_handle,
  &PowerInt_Event_message_type_support_handle,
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

}  // namespace rosidl_typesupport_c

}  // namespace srv

}  // namespace pkg_03_services

#ifdef __cplusplus
extern "C"
{
#endif

const rosidl_service_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_c, pkg_03_services, srv, PowerInt)() {
  return &::pkg_03_services::srv::rosidl_typesupport_c::PowerInt_service_type_support_handle;
}

#ifdef __cplusplus
}
#endif
