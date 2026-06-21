// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from pkg_04_msgs:msg/Promedio.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "pkg_04_msgs/msg/promedio.hpp"


#ifndef PKG_04_MSGS__MSG__DETAIL__PROMEDIO__TRAITS_HPP_
#define PKG_04_MSGS__MSG__DETAIL__PROMEDIO__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "pkg_04_msgs/msg/detail/promedio__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace pkg_04_msgs
{

namespace msg
{

inline void to_flow_style_yaml(
  const Promedio & msg,
  std::ostream & out)
{
  out << "{";
  // member: promedio
  {
    out << "promedio: ";
    rosidl_generator_traits::value_to_yaml(msg.promedio, out);
    out << ", ";
  }

  // member: msg
  {
    out << "msg: ";
    rosidl_generator_traits::value_to_yaml(msg.msg, out);
    out << ", ";
  }

  // member: enteros
  {
    if (msg.enteros.size() == 0) {
      out << "enteros: []";
    } else {
      out << "enteros: [";
      size_t pending_items = msg.enteros.size();
      for (auto item : msg.enteros) {
        rosidl_generator_traits::value_to_yaml(item, out);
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
  const Promedio & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: promedio
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "promedio: ";
    rosidl_generator_traits::value_to_yaml(msg.promedio, out);
    out << "\n";
  }

  // member: msg
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "msg: ";
    rosidl_generator_traits::value_to_yaml(msg.msg, out);
    out << "\n";
  }

  // member: enteros
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.enteros.size() == 0) {
      out << "enteros: []\n";
    } else {
      out << "enteros:\n";
      for (auto item : msg.enteros) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "- ";
        rosidl_generator_traits::value_to_yaml(item, out);
        out << "\n";
      }
    }
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const Promedio & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace msg

}  // namespace pkg_04_msgs

namespace rosidl_generator_traits
{

[[deprecated("use pkg_04_msgs::msg::to_block_style_yaml() instead")]]
inline void to_yaml(
  const pkg_04_msgs::msg::Promedio & msg,
  std::ostream & out, size_t indentation = 0)
{
  pkg_04_msgs::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use pkg_04_msgs::msg::to_yaml() instead")]]
inline std::string to_yaml(const pkg_04_msgs::msg::Promedio & msg)
{
  return pkg_04_msgs::msg::to_yaml(msg);
}

template<>
inline const char * data_type<pkg_04_msgs::msg::Promedio>()
{
  return "pkg_04_msgs::msg::Promedio";
}

template<>
inline const char * name<pkg_04_msgs::msg::Promedio>()
{
  return "pkg_04_msgs/msg/Promedio";
}

template<>
struct has_fixed_size<pkg_04_msgs::msg::Promedio>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<pkg_04_msgs::msg::Promedio>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<pkg_04_msgs::msg::Promedio>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // PKG_04_MSGS__MSG__DETAIL__PROMEDIO__TRAITS_HPP_
