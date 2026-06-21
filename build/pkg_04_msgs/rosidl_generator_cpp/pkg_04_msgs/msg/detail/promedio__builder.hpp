// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from pkg_04_msgs:msg/Promedio.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "pkg_04_msgs/msg/promedio.hpp"


#ifndef PKG_04_MSGS__MSG__DETAIL__PROMEDIO__BUILDER_HPP_
#define PKG_04_MSGS__MSG__DETAIL__PROMEDIO__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "pkg_04_msgs/msg/detail/promedio__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace pkg_04_msgs
{

namespace msg
{

namespace builder
{

class Init_Promedio_enteros
{
public:
  explicit Init_Promedio_enteros(::pkg_04_msgs::msg::Promedio & msg)
  : msg_(msg)
  {}
  ::pkg_04_msgs::msg::Promedio enteros(::pkg_04_msgs::msg::Promedio::_enteros_type arg)
  {
    msg_.enteros = std::move(arg);
    return std::move(msg_);
  }

private:
  ::pkg_04_msgs::msg::Promedio msg_;
};

class Init_Promedio_msg
{
public:
  explicit Init_Promedio_msg(::pkg_04_msgs::msg::Promedio & msg)
  : msg_(msg)
  {}
  Init_Promedio_enteros msg(::pkg_04_msgs::msg::Promedio::_msg_type arg)
  {
    msg_.msg = std::move(arg);
    return Init_Promedio_enteros(msg_);
  }

private:
  ::pkg_04_msgs::msg::Promedio msg_;
};

class Init_Promedio_promedio
{
public:
  Init_Promedio_promedio()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_Promedio_msg promedio(::pkg_04_msgs::msg::Promedio::_promedio_type arg)
  {
    msg_.promedio = std::move(arg);
    return Init_Promedio_msg(msg_);
  }

private:
  ::pkg_04_msgs::msg::Promedio msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::pkg_04_msgs::msg::Promedio>()
{
  return pkg_04_msgs::msg::builder::Init_Promedio_promedio();
}

}  // namespace pkg_04_msgs

#endif  // PKG_04_MSGS__MSG__DETAIL__PROMEDIO__BUILDER_HPP_
