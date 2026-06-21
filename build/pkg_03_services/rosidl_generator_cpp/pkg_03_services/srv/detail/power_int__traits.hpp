// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from pkg_03_services:srv/PowerInt.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "pkg_03_services/srv/power_int.hpp"


#ifndef PKG_03_SERVICES__SRV__DETAIL__POWER_INT__TRAITS_HPP_
#define PKG_03_SERVICES__SRV__DETAIL__POWER_INT__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "pkg_03_services/srv/detail/power_int__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace pkg_03_services
{

namespace srv
{

inline void to_flow_style_yaml(
  const PowerInt_Request & msg,
  std::ostream & out)
{
  out << "{";
  // member: base
  {
    out << "base: ";
    rosidl_generator_traits::value_to_yaml(msg.base, out);
    out << ", ";
  }

  // member: exponent
  {
    out << "exponent: ";
    rosidl_generator_traits::value_to_yaml(msg.exponent, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const PowerInt_Request & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: base
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "base: ";
    rosidl_generator_traits::value_to_yaml(msg.base, out);
    out << "\n";
  }

  // member: exponent
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "exponent: ";
    rosidl_generator_traits::value_to_yaml(msg.exponent, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const PowerInt_Request & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace srv

}  // namespace pkg_03_services

namespace rosidl_generator_traits
{

[[deprecated("use pkg_03_services::srv::to_block_style_yaml() instead")]]
inline void to_yaml(
  const pkg_03_services::srv::PowerInt_Request & msg,
  std::ostream & out, size_t indentation = 0)
{
  pkg_03_services::srv::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use pkg_03_services::srv::to_yaml() instead")]]
inline std::string to_yaml(const pkg_03_services::srv::PowerInt_Request & msg)
{
  return pkg_03_services::srv::to_yaml(msg);
}

template<>
inline const char * data_type<pkg_03_services::srv::PowerInt_Request>()
{
  return "pkg_03_services::srv::PowerInt_Request";
}

template<>
inline const char * name<pkg_03_services::srv::PowerInt_Request>()
{
  return "pkg_03_services/srv/PowerInt_Request";
}

template<>
struct has_fixed_size<pkg_03_services::srv::PowerInt_Request>
  : std::integral_constant<bool, true> {};

template<>
struct has_bounded_size<pkg_03_services::srv::PowerInt_Request>
  : std::integral_constant<bool, true> {};

template<>
struct is_message<pkg_03_services::srv::PowerInt_Request>
  : std::true_type {};

}  // namespace rosidl_generator_traits

namespace pkg_03_services
{

namespace srv
{

inline void to_flow_style_yaml(
  const PowerInt_Response & msg,
  std::ostream & out)
{
  out << "{";
  // member: result
  {
    out << "result: ";
    rosidl_generator_traits::value_to_yaml(msg.result, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const PowerInt_Response & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: result
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "result: ";
    rosidl_generator_traits::value_to_yaml(msg.result, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const PowerInt_Response & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace srv

}  // namespace pkg_03_services

namespace rosidl_generator_traits
{

[[deprecated("use pkg_03_services::srv::to_block_style_yaml() instead")]]
inline void to_yaml(
  const pkg_03_services::srv::PowerInt_Response & msg,
  std::ostream & out, size_t indentation = 0)
{
  pkg_03_services::srv::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use pkg_03_services::srv::to_yaml() instead")]]
inline std::string to_yaml(const pkg_03_services::srv::PowerInt_Response & msg)
{
  return pkg_03_services::srv::to_yaml(msg);
}

template<>
inline const char * data_type<pkg_03_services::srv::PowerInt_Response>()
{
  return "pkg_03_services::srv::PowerInt_Response";
}

template<>
inline const char * name<pkg_03_services::srv::PowerInt_Response>()
{
  return "pkg_03_services/srv/PowerInt_Response";
}

template<>
struct has_fixed_size<pkg_03_services::srv::PowerInt_Response>
  : std::integral_constant<bool, true> {};

template<>
struct has_bounded_size<pkg_03_services::srv::PowerInt_Response>
  : std::integral_constant<bool, true> {};

template<>
struct is_message<pkg_03_services::srv::PowerInt_Response>
  : std::true_type {};

}  // namespace rosidl_generator_traits

// Include directives for member types
// Member 'info'
#include "service_msgs/msg/detail/service_event_info__traits.hpp"

namespace pkg_03_services
{

namespace srv
{

inline void to_flow_style_yaml(
  const PowerInt_Event & msg,
  std::ostream & out)
{
  out << "{";
  // member: info
  {
    out << "info: ";
    to_flow_style_yaml(msg.info, out);
    out << ", ";
  }

  // member: request
  {
    if (msg.request.size() == 0) {
      out << "request: []";
    } else {
      out << "request: [";
      size_t pending_items = msg.request.size();
      for (auto item : msg.request) {
        to_flow_style_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
    out << ", ";
  }

  // member: response
  {
    if (msg.response.size() == 0) {
      out << "response: []";
    } else {
      out << "response: [";
      size_t pending_items = msg.response.size();
      for (auto item : msg.response) {
        to_flow_style_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const PowerInt_Event & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: info
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "info:\n";
    to_block_style_yaml(msg.info, out, indentation + 2);
  }

  // member: request
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.request.size() == 0) {
      out << "request: []\n";
    } else {
      out << "request:\n";
      for (auto item : msg.request) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "-\n";
        to_block_style_yaml(item, out, indentation + 2);
      }
    }
  }

  // member: response
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.response.size() == 0) {
      out << "response: []\n";
    } else {
      out << "response:\n";
      for (auto item : msg.response) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "-\n";
        to_block_style_yaml(item, out, indentation + 2);
      }
    }
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const PowerInt_Event & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace srv

}  // namespace pkg_03_services

namespace rosidl_generator_traits
{

[[deprecated("use pkg_03_services::srv::to_block_style_yaml() instead")]]
inline void to_yaml(
  const pkg_03_services::srv::PowerInt_Event & msg,
  std::ostream & out, size_t indentation = 0)
{
  pkg_03_services::srv::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use pkg_03_services::srv::to_yaml() instead")]]
inline std::string to_yaml(const pkg_03_services::srv::PowerInt_Event & msg)
{
  return pkg_03_services::srv::to_yaml(msg);
}

template<>
inline const char * data_type<pkg_03_services::srv::PowerInt_Event>()
{
  return "pkg_03_services::srv::PowerInt_Event";
}

template<>
inline const char * name<pkg_03_services::srv::PowerInt_Event>()
{
  return "pkg_03_services/srv/PowerInt_Event";
}

template<>
struct has_fixed_size<pkg_03_services::srv::PowerInt_Event>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<pkg_03_services::srv::PowerInt_Event>
  : std::integral_constant<bool, has_bounded_size<pkg_03_services::srv::PowerInt_Request>::value && has_bounded_size<pkg_03_services::srv::PowerInt_Response>::value && has_bounded_size<service_msgs::msg::ServiceEventInfo>::value> {};

template<>
struct is_message<pkg_03_services::srv::PowerInt_Event>
  : std::true_type {};

}  // namespace rosidl_generator_traits

namespace rosidl_generator_traits
{

template<>
inline const char * data_type<pkg_03_services::srv::PowerInt>()
{
  return "pkg_03_services::srv::PowerInt";
}

template<>
inline const char * name<pkg_03_services::srv::PowerInt>()
{
  return "pkg_03_services/srv/PowerInt";
}

template<>
struct has_fixed_size<pkg_03_services::srv::PowerInt>
  : std::integral_constant<
    bool,
    has_fixed_size<pkg_03_services::srv::PowerInt_Request>::value &&
    has_fixed_size<pkg_03_services::srv::PowerInt_Response>::value
  >
{
};

template<>
struct has_bounded_size<pkg_03_services::srv::PowerInt>
  : std::integral_constant<
    bool,
    has_bounded_size<pkg_03_services::srv::PowerInt_Request>::value &&
    has_bounded_size<pkg_03_services::srv::PowerInt_Response>::value
  >
{
};

template<>
struct is_service<pkg_03_services::srv::PowerInt>
  : std::true_type
{
};

template<>
struct is_service_request<pkg_03_services::srv::PowerInt_Request>
  : std::true_type
{
};

template<>
struct is_service_response<pkg_03_services::srv::PowerInt_Response>
  : std::true_type
{
};

}  // namespace rosidl_generator_traits

#endif  // PKG_03_SERVICES__SRV__DETAIL__POWER_INT__TRAITS_HPP_
