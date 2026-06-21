// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from pkg_03_services:srv/PowerInt.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "pkg_03_services/srv/power_int.hpp"


#ifndef PKG_03_SERVICES__SRV__DETAIL__POWER_INT__BUILDER_HPP_
#define PKG_03_SERVICES__SRV__DETAIL__POWER_INT__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "pkg_03_services/srv/detail/power_int__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace pkg_03_services
{

namespace srv
{

namespace builder
{

class Init_PowerInt_Request_exponent
{
public:
  explicit Init_PowerInt_Request_exponent(::pkg_03_services::srv::PowerInt_Request & msg)
  : msg_(msg)
  {}
  ::pkg_03_services::srv::PowerInt_Request exponent(::pkg_03_services::srv::PowerInt_Request::_exponent_type arg)
  {
    msg_.exponent = std::move(arg);
    return std::move(msg_);
  }

private:
  ::pkg_03_services::srv::PowerInt_Request msg_;
};

class Init_PowerInt_Request_base
{
public:
  Init_PowerInt_Request_base()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_PowerInt_Request_exponent base(::pkg_03_services::srv::PowerInt_Request::_base_type arg)
  {
    msg_.base = std::move(arg);
    return Init_PowerInt_Request_exponent(msg_);
  }

private:
  ::pkg_03_services::srv::PowerInt_Request msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::pkg_03_services::srv::PowerInt_Request>()
{
  return pkg_03_services::srv::builder::Init_PowerInt_Request_base();
}

}  // namespace pkg_03_services


namespace pkg_03_services
{

namespace srv
{

namespace builder
{

class Init_PowerInt_Response_result
{
public:
  Init_PowerInt_Response_result()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  ::pkg_03_services::srv::PowerInt_Response result(::pkg_03_services::srv::PowerInt_Response::_result_type arg)
  {
    msg_.result = std::move(arg);
    return std::move(msg_);
  }

private:
  ::pkg_03_services::srv::PowerInt_Response msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::pkg_03_services::srv::PowerInt_Response>()
{
  return pkg_03_services::srv::builder::Init_PowerInt_Response_result();
}

}  // namespace pkg_03_services


namespace pkg_03_services
{

namespace srv
{

namespace builder
{

class Init_PowerInt_Event_response
{
public:
  explicit Init_PowerInt_Event_response(::pkg_03_services::srv::PowerInt_Event & msg)
  : msg_(msg)
  {}
  ::pkg_03_services::srv::PowerInt_Event response(::pkg_03_services::srv::PowerInt_Event::_response_type arg)
  {
    msg_.response = std::move(arg);
    return std::move(msg_);
  }

private:
  ::pkg_03_services::srv::PowerInt_Event msg_;
};

class Init_PowerInt_Event_request
{
public:
  explicit Init_PowerInt_Event_request(::pkg_03_services::srv::PowerInt_Event & msg)
  : msg_(msg)
  {}
  Init_PowerInt_Event_response request(::pkg_03_services::srv::PowerInt_Event::_request_type arg)
  {
    msg_.request = std::move(arg);
    return Init_PowerInt_Event_response(msg_);
  }

private:
  ::pkg_03_services::srv::PowerInt_Event msg_;
};

class Init_PowerInt_Event_info
{
public:
  Init_PowerInt_Event_info()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_PowerInt_Event_request info(::pkg_03_services::srv::PowerInt_Event::_info_type arg)
  {
    msg_.info = std::move(arg);
    return Init_PowerInt_Event_request(msg_);
  }

private:
  ::pkg_03_services::srv::PowerInt_Event msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::pkg_03_services::srv::PowerInt_Event>()
{
  return pkg_03_services::srv::builder::Init_PowerInt_Event_info();
}

}  // namespace pkg_03_services

#endif  // PKG_03_SERVICES__SRV__DETAIL__POWER_INT__BUILDER_HPP_
