// generated from rosidl_generator_c/resource/idl__description.c.em
// with input from my_custom_interfaces:srv/ControlGpioLed.idl
// generated code does not contain a copyright notice

#include "my_custom_interfaces/srv/detail/control_gpio_led__functions.h"

ROSIDL_GENERATOR_C_PUBLIC_my_custom_interfaces
const rosidl_type_hash_t *
my_custom_interfaces__srv__ControlGpioLed__get_type_hash(
  const rosidl_service_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_type_hash_t hash = {1, {
      0xdf, 0x82, 0x07, 0xc6, 0x6b, 0x9d, 0x75, 0xd8,
      0x28, 0xff, 0x3f, 0x7e, 0xeb, 0xae, 0x8c, 0x1c,
      0xcb, 0xab, 0xd9, 0x1d, 0x78, 0x33, 0xe1, 0x46,
      0xc6, 0x63, 0xe5, 0xfc, 0x7e, 0xf8, 0x6e, 0x5d,
    }};
  return &hash;
}

ROSIDL_GENERATOR_C_PUBLIC_my_custom_interfaces
const rosidl_type_hash_t *
my_custom_interfaces__srv__ControlGpioLed_Request__get_type_hash(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_type_hash_t hash = {1, {
      0x00, 0x5d, 0xfc, 0x44, 0x56, 0xcd, 0x69, 0x97,
      0x34, 0xde, 0xd8, 0xdd, 0x56, 0xa5, 0x22, 0x7f,
      0x01, 0xe6, 0x3e, 0xea, 0xed, 0x1e, 0xcf, 0xa9,
      0xa0, 0xae, 0xbe, 0x97, 0x16, 0xeb, 0xfa, 0x00,
    }};
  return &hash;
}

ROSIDL_GENERATOR_C_PUBLIC_my_custom_interfaces
const rosidl_type_hash_t *
my_custom_interfaces__srv__ControlGpioLed_Response__get_type_hash(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_type_hash_t hash = {1, {
      0x6f, 0xf6, 0xab, 0x13, 0x31, 0xed, 0x8b, 0xae,
      0xb2, 0x33, 0x06, 0xfd, 0xc5, 0xf9, 0x34, 0x28,
      0x86, 0x19, 0x45, 0xff, 0xdf, 0x69, 0xa5, 0xb3,
      0x2c, 0x15, 0xb6, 0x2f, 0x99, 0xbc, 0x6f, 0xf6,
    }};
  return &hash;
}

ROSIDL_GENERATOR_C_PUBLIC_my_custom_interfaces
const rosidl_type_hash_t *
my_custom_interfaces__srv__ControlGpioLed_Event__get_type_hash(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_type_hash_t hash = {1, {
      0x89, 0xba, 0xd9, 0x7a, 0x7e, 0xa0, 0x2c, 0x14,
      0xf0, 0xbd, 0xce, 0xf7, 0x87, 0xbc, 0xa7, 0x2a,
      0xad, 0x13, 0x52, 0xe2, 0xed, 0x58, 0x41, 0x19,
      0x3d, 0xf1, 0x7b, 0xa0, 0xcc, 0x69, 0x45, 0x00,
    }};
  return &hash;
}

#include <assert.h>
#include <string.h>

// Include directives for referenced types
#include "builtin_interfaces/msg/detail/time__functions.h"
#include "service_msgs/msg/detail/service_event_info__functions.h"

// Hashes for external referenced types
#ifndef NDEBUG
static const rosidl_type_hash_t builtin_interfaces__msg__Time__EXPECTED_HASH = {1, {
    0xb1, 0x06, 0x23, 0x5e, 0x25, 0xa4, 0xc5, 0xed,
    0x35, 0x09, 0x8a, 0xa0, 0xa6, 0x1a, 0x3e, 0xe9,
    0xc9, 0xb1, 0x8d, 0x19, 0x7f, 0x39, 0x8b, 0x0e,
    0x42, 0x06, 0xce, 0xa9, 0xac, 0xf9, 0xc1, 0x97,
  }};
static const rosidl_type_hash_t service_msgs__msg__ServiceEventInfo__EXPECTED_HASH = {1, {
    0x41, 0xbc, 0xbb, 0xe0, 0x7a, 0x75, 0xc9, 0xb5,
    0x2b, 0xc9, 0x6b, 0xfd, 0x5c, 0x24, 0xd7, 0xf0,
    0xfc, 0x0a, 0x08, 0xc0, 0xcb, 0x79, 0x21, 0xb3,
    0x37, 0x3c, 0x57, 0x32, 0x34, 0x5a, 0x6f, 0x45,
  }};
#endif

static char my_custom_interfaces__srv__ControlGpioLed__TYPE_NAME[] = "my_custom_interfaces/srv/ControlGpioLed";
static char builtin_interfaces__msg__Time__TYPE_NAME[] = "builtin_interfaces/msg/Time";
static char my_custom_interfaces__srv__ControlGpioLed_Event__TYPE_NAME[] = "my_custom_interfaces/srv/ControlGpioLed_Event";
static char my_custom_interfaces__srv__ControlGpioLed_Request__TYPE_NAME[] = "my_custom_interfaces/srv/ControlGpioLed_Request";
static char my_custom_interfaces__srv__ControlGpioLed_Response__TYPE_NAME[] = "my_custom_interfaces/srv/ControlGpioLed_Response";
static char service_msgs__msg__ServiceEventInfo__TYPE_NAME[] = "service_msgs/msg/ServiceEventInfo";

// Define type names, field names, and default values
static char my_custom_interfaces__srv__ControlGpioLed__FIELD_NAME__request_message[] = "request_message";
static char my_custom_interfaces__srv__ControlGpioLed__FIELD_NAME__response_message[] = "response_message";
static char my_custom_interfaces__srv__ControlGpioLed__FIELD_NAME__event_message[] = "event_message";

static rosidl_runtime_c__type_description__Field my_custom_interfaces__srv__ControlGpioLed__FIELDS[] = {
  {
    {my_custom_interfaces__srv__ControlGpioLed__FIELD_NAME__request_message, 15, 15},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_NESTED_TYPE,
      0,
      0,
      {my_custom_interfaces__srv__ControlGpioLed_Request__TYPE_NAME, 47, 47},
    },
    {NULL, 0, 0},
  },
  {
    {my_custom_interfaces__srv__ControlGpioLed__FIELD_NAME__response_message, 16, 16},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_NESTED_TYPE,
      0,
      0,
      {my_custom_interfaces__srv__ControlGpioLed_Response__TYPE_NAME, 48, 48},
    },
    {NULL, 0, 0},
  },
  {
    {my_custom_interfaces__srv__ControlGpioLed__FIELD_NAME__event_message, 13, 13},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_NESTED_TYPE,
      0,
      0,
      {my_custom_interfaces__srv__ControlGpioLed_Event__TYPE_NAME, 45, 45},
    },
    {NULL, 0, 0},
  },
};

static rosidl_runtime_c__type_description__IndividualTypeDescription my_custom_interfaces__srv__ControlGpioLed__REFERENCED_TYPE_DESCRIPTIONS[] = {
  {
    {builtin_interfaces__msg__Time__TYPE_NAME, 27, 27},
    {NULL, 0, 0},
  },
  {
    {my_custom_interfaces__srv__ControlGpioLed_Event__TYPE_NAME, 45, 45},
    {NULL, 0, 0},
  },
  {
    {my_custom_interfaces__srv__ControlGpioLed_Request__TYPE_NAME, 47, 47},
    {NULL, 0, 0},
  },
  {
    {my_custom_interfaces__srv__ControlGpioLed_Response__TYPE_NAME, 48, 48},
    {NULL, 0, 0},
  },
  {
    {service_msgs__msg__ServiceEventInfo__TYPE_NAME, 33, 33},
    {NULL, 0, 0},
  },
};

const rosidl_runtime_c__type_description__TypeDescription *
my_custom_interfaces__srv__ControlGpioLed__get_type_description(
  const rosidl_service_type_support_t * type_support)
{
  (void)type_support;
  static bool constructed = false;
  static const rosidl_runtime_c__type_description__TypeDescription description = {
    {
      {my_custom_interfaces__srv__ControlGpioLed__TYPE_NAME, 39, 39},
      {my_custom_interfaces__srv__ControlGpioLed__FIELDS, 3, 3},
    },
    {my_custom_interfaces__srv__ControlGpioLed__REFERENCED_TYPE_DESCRIPTIONS, 5, 5},
  };
  if (!constructed) {
    assert(0 == memcmp(&builtin_interfaces__msg__Time__EXPECTED_HASH, builtin_interfaces__msg__Time__get_type_hash(NULL), sizeof(rosidl_type_hash_t)));
    description.referenced_type_descriptions.data[0].fields = builtin_interfaces__msg__Time__get_type_description(NULL)->type_description.fields;
    description.referenced_type_descriptions.data[1].fields = my_custom_interfaces__srv__ControlGpioLed_Event__get_type_description(NULL)->type_description.fields;
    description.referenced_type_descriptions.data[2].fields = my_custom_interfaces__srv__ControlGpioLed_Request__get_type_description(NULL)->type_description.fields;
    description.referenced_type_descriptions.data[3].fields = my_custom_interfaces__srv__ControlGpioLed_Response__get_type_description(NULL)->type_description.fields;
    assert(0 == memcmp(&service_msgs__msg__ServiceEventInfo__EXPECTED_HASH, service_msgs__msg__ServiceEventInfo__get_type_hash(NULL), sizeof(rosidl_type_hash_t)));
    description.referenced_type_descriptions.data[4].fields = service_msgs__msg__ServiceEventInfo__get_type_description(NULL)->type_description.fields;
    constructed = true;
  }
  return &description;
}
// Define type names, field names, and default values
static char my_custom_interfaces__srv__ControlGpioLed_Request__FIELD_NAME__gpio_state_goal[] = "gpio_state_goal";

static rosidl_runtime_c__type_description__Field my_custom_interfaces__srv__ControlGpioLed_Request__FIELDS[] = {
  {
    {my_custom_interfaces__srv__ControlGpioLed_Request__FIELD_NAME__gpio_state_goal, 15, 15},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_BOOLEAN,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
};

const rosidl_runtime_c__type_description__TypeDescription *
my_custom_interfaces__srv__ControlGpioLed_Request__get_type_description(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static bool constructed = false;
  static const rosidl_runtime_c__type_description__TypeDescription description = {
    {
      {my_custom_interfaces__srv__ControlGpioLed_Request__TYPE_NAME, 47, 47},
      {my_custom_interfaces__srv__ControlGpioLed_Request__FIELDS, 1, 1},
    },
    {NULL, 0, 0},
  };
  if (!constructed) {
    constructed = true;
  }
  return &description;
}
// Define type names, field names, and default values
static char my_custom_interfaces__srv__ControlGpioLed_Response__FIELD_NAME__success[] = "success";
static char my_custom_interfaces__srv__ControlGpioLed_Response__FIELD_NAME__error[] = "error";

static rosidl_runtime_c__type_description__Field my_custom_interfaces__srv__ControlGpioLed_Response__FIELDS[] = {
  {
    {my_custom_interfaces__srv__ControlGpioLed_Response__FIELD_NAME__success, 7, 7},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_BOOLEAN,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {my_custom_interfaces__srv__ControlGpioLed_Response__FIELD_NAME__error, 5, 5},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
};

const rosidl_runtime_c__type_description__TypeDescription *
my_custom_interfaces__srv__ControlGpioLed_Response__get_type_description(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static bool constructed = false;
  static const rosidl_runtime_c__type_description__TypeDescription description = {
    {
      {my_custom_interfaces__srv__ControlGpioLed_Response__TYPE_NAME, 48, 48},
      {my_custom_interfaces__srv__ControlGpioLed_Response__FIELDS, 2, 2},
    },
    {NULL, 0, 0},
  };
  if (!constructed) {
    constructed = true;
  }
  return &description;
}
// Define type names, field names, and default values
static char my_custom_interfaces__srv__ControlGpioLed_Event__FIELD_NAME__info[] = "info";
static char my_custom_interfaces__srv__ControlGpioLed_Event__FIELD_NAME__request[] = "request";
static char my_custom_interfaces__srv__ControlGpioLed_Event__FIELD_NAME__response[] = "response";

static rosidl_runtime_c__type_description__Field my_custom_interfaces__srv__ControlGpioLed_Event__FIELDS[] = {
  {
    {my_custom_interfaces__srv__ControlGpioLed_Event__FIELD_NAME__info, 4, 4},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_NESTED_TYPE,
      0,
      0,
      {service_msgs__msg__ServiceEventInfo__TYPE_NAME, 33, 33},
    },
    {NULL, 0, 0},
  },
  {
    {my_custom_interfaces__srv__ControlGpioLed_Event__FIELD_NAME__request, 7, 7},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_NESTED_TYPE_BOUNDED_SEQUENCE,
      1,
      0,
      {my_custom_interfaces__srv__ControlGpioLed_Request__TYPE_NAME, 47, 47},
    },
    {NULL, 0, 0},
  },
  {
    {my_custom_interfaces__srv__ControlGpioLed_Event__FIELD_NAME__response, 8, 8},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_NESTED_TYPE_BOUNDED_SEQUENCE,
      1,
      0,
      {my_custom_interfaces__srv__ControlGpioLed_Response__TYPE_NAME, 48, 48},
    },
    {NULL, 0, 0},
  },
};

static rosidl_runtime_c__type_description__IndividualTypeDescription my_custom_interfaces__srv__ControlGpioLed_Event__REFERENCED_TYPE_DESCRIPTIONS[] = {
  {
    {builtin_interfaces__msg__Time__TYPE_NAME, 27, 27},
    {NULL, 0, 0},
  },
  {
    {my_custom_interfaces__srv__ControlGpioLed_Request__TYPE_NAME, 47, 47},
    {NULL, 0, 0},
  },
  {
    {my_custom_interfaces__srv__ControlGpioLed_Response__TYPE_NAME, 48, 48},
    {NULL, 0, 0},
  },
  {
    {service_msgs__msg__ServiceEventInfo__TYPE_NAME, 33, 33},
    {NULL, 0, 0},
  },
};

const rosidl_runtime_c__type_description__TypeDescription *
my_custom_interfaces__srv__ControlGpioLed_Event__get_type_description(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static bool constructed = false;
  static const rosidl_runtime_c__type_description__TypeDescription description = {
    {
      {my_custom_interfaces__srv__ControlGpioLed_Event__TYPE_NAME, 45, 45},
      {my_custom_interfaces__srv__ControlGpioLed_Event__FIELDS, 3, 3},
    },
    {my_custom_interfaces__srv__ControlGpioLed_Event__REFERENCED_TYPE_DESCRIPTIONS, 4, 4},
  };
  if (!constructed) {
    assert(0 == memcmp(&builtin_interfaces__msg__Time__EXPECTED_HASH, builtin_interfaces__msg__Time__get_type_hash(NULL), sizeof(rosidl_type_hash_t)));
    description.referenced_type_descriptions.data[0].fields = builtin_interfaces__msg__Time__get_type_description(NULL)->type_description.fields;
    description.referenced_type_descriptions.data[1].fields = my_custom_interfaces__srv__ControlGpioLed_Request__get_type_description(NULL)->type_description.fields;
    description.referenced_type_descriptions.data[2].fields = my_custom_interfaces__srv__ControlGpioLed_Response__get_type_description(NULL)->type_description.fields;
    assert(0 == memcmp(&service_msgs__msg__ServiceEventInfo__EXPECTED_HASH, service_msgs__msg__ServiceEventInfo__get_type_hash(NULL), sizeof(rosidl_type_hash_t)));
    description.referenced_type_descriptions.data[3].fields = service_msgs__msg__ServiceEventInfo__get_type_description(NULL)->type_description.fields;
    constructed = true;
  }
  return &description;
}

static char toplevel_type_raw_source[] =
  "bool gpio_state_goal\n"
  "---\n"
  "bool success\n"
  "string error";

static char srv_encoding[] = "srv";
static char implicit_encoding[] = "implicit";

// Define all individual source functions

const rosidl_runtime_c__type_description__TypeSource *
my_custom_interfaces__srv__ControlGpioLed__get_individual_type_description_source(
  const rosidl_service_type_support_t * type_support)
{
  (void)type_support;
  static const rosidl_runtime_c__type_description__TypeSource source = {
    {my_custom_interfaces__srv__ControlGpioLed__TYPE_NAME, 39, 39},
    {srv_encoding, 3, 3},
    {toplevel_type_raw_source, 51, 51},
  };
  return &source;
}

const rosidl_runtime_c__type_description__TypeSource *
my_custom_interfaces__srv__ControlGpioLed_Request__get_individual_type_description_source(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static const rosidl_runtime_c__type_description__TypeSource source = {
    {my_custom_interfaces__srv__ControlGpioLed_Request__TYPE_NAME, 47, 47},
    {implicit_encoding, 8, 8},
    {NULL, 0, 0},
  };
  return &source;
}

const rosidl_runtime_c__type_description__TypeSource *
my_custom_interfaces__srv__ControlGpioLed_Response__get_individual_type_description_source(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static const rosidl_runtime_c__type_description__TypeSource source = {
    {my_custom_interfaces__srv__ControlGpioLed_Response__TYPE_NAME, 48, 48},
    {implicit_encoding, 8, 8},
    {NULL, 0, 0},
  };
  return &source;
}

const rosidl_runtime_c__type_description__TypeSource *
my_custom_interfaces__srv__ControlGpioLed_Event__get_individual_type_description_source(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static const rosidl_runtime_c__type_description__TypeSource source = {
    {my_custom_interfaces__srv__ControlGpioLed_Event__TYPE_NAME, 45, 45},
    {implicit_encoding, 8, 8},
    {NULL, 0, 0},
  };
  return &source;
}

const rosidl_runtime_c__type_description__TypeSource__Sequence *
my_custom_interfaces__srv__ControlGpioLed__get_type_description_sources(
  const rosidl_service_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_runtime_c__type_description__TypeSource sources[6];
  static const rosidl_runtime_c__type_description__TypeSource__Sequence source_sequence = {sources, 6, 6};
  static bool constructed = false;
  if (!constructed) {
    sources[0] = *my_custom_interfaces__srv__ControlGpioLed__get_individual_type_description_source(NULL),
    sources[1] = *builtin_interfaces__msg__Time__get_individual_type_description_source(NULL);
    sources[2] = *my_custom_interfaces__srv__ControlGpioLed_Event__get_individual_type_description_source(NULL);
    sources[3] = *my_custom_interfaces__srv__ControlGpioLed_Request__get_individual_type_description_source(NULL);
    sources[4] = *my_custom_interfaces__srv__ControlGpioLed_Response__get_individual_type_description_source(NULL);
    sources[5] = *service_msgs__msg__ServiceEventInfo__get_individual_type_description_source(NULL);
    constructed = true;
  }
  return &source_sequence;
}

const rosidl_runtime_c__type_description__TypeSource__Sequence *
my_custom_interfaces__srv__ControlGpioLed_Request__get_type_description_sources(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_runtime_c__type_description__TypeSource sources[1];
  static const rosidl_runtime_c__type_description__TypeSource__Sequence source_sequence = {sources, 1, 1};
  static bool constructed = false;
  if (!constructed) {
    sources[0] = *my_custom_interfaces__srv__ControlGpioLed_Request__get_individual_type_description_source(NULL),
    constructed = true;
  }
  return &source_sequence;
}

const rosidl_runtime_c__type_description__TypeSource__Sequence *
my_custom_interfaces__srv__ControlGpioLed_Response__get_type_description_sources(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_runtime_c__type_description__TypeSource sources[1];
  static const rosidl_runtime_c__type_description__TypeSource__Sequence source_sequence = {sources, 1, 1};
  static bool constructed = false;
  if (!constructed) {
    sources[0] = *my_custom_interfaces__srv__ControlGpioLed_Response__get_individual_type_description_source(NULL),
    constructed = true;
  }
  return &source_sequence;
}

const rosidl_runtime_c__type_description__TypeSource__Sequence *
my_custom_interfaces__srv__ControlGpioLed_Event__get_type_description_sources(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_runtime_c__type_description__TypeSource sources[5];
  static const rosidl_runtime_c__type_description__TypeSource__Sequence source_sequence = {sources, 5, 5};
  static bool constructed = false;
  if (!constructed) {
    sources[0] = *my_custom_interfaces__srv__ControlGpioLed_Event__get_individual_type_description_source(NULL),
    sources[1] = *builtin_interfaces__msg__Time__get_individual_type_description_source(NULL);
    sources[2] = *my_custom_interfaces__srv__ControlGpioLed_Request__get_individual_type_description_source(NULL);
    sources[3] = *my_custom_interfaces__srv__ControlGpioLed_Response__get_individual_type_description_source(NULL);
    sources[4] = *service_msgs__msg__ServiceEventInfo__get_individual_type_description_source(NULL);
    constructed = true;
  }
  return &source_sequence;
}
