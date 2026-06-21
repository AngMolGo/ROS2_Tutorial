// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from my_custom_interfaces:srv/ControlGpioLed.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "my_custom_interfaces/srv/control_gpio_led.hpp"


#ifndef MY_CUSTOM_INTERFACES__SRV__DETAIL__CONTROL_GPIO_LED__BUILDER_HPP_
#define MY_CUSTOM_INTERFACES__SRV__DETAIL__CONTROL_GPIO_LED__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "my_custom_interfaces/srv/detail/control_gpio_led__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace my_custom_interfaces
{

namespace srv
{

namespace builder
{

class Init_ControlGpioLed_Request_gpio_state_goal
{
public:
  Init_ControlGpioLed_Request_gpio_state_goal()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  ::my_custom_interfaces::srv::ControlGpioLed_Request gpio_state_goal(::my_custom_interfaces::srv::ControlGpioLed_Request::_gpio_state_goal_type arg)
  {
    msg_.gpio_state_goal = std::move(arg);
    return std::move(msg_);
  }

private:
  ::my_custom_interfaces::srv::ControlGpioLed_Request msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::my_custom_interfaces::srv::ControlGpioLed_Request>()
{
  return my_custom_interfaces::srv::builder::Init_ControlGpioLed_Request_gpio_state_goal();
}

}  // namespace my_custom_interfaces


namespace my_custom_interfaces
{

namespace srv
{

namespace builder
{

class Init_ControlGpioLed_Response_error
{
public:
  explicit Init_ControlGpioLed_Response_error(::my_custom_interfaces::srv::ControlGpioLed_Response & msg)
  : msg_(msg)
  {}
  ::my_custom_interfaces::srv::ControlGpioLed_Response error(::my_custom_interfaces::srv::ControlGpioLed_Response::_error_type arg)
  {
    msg_.error = std::move(arg);
    return std::move(msg_);
  }

private:
  ::my_custom_interfaces::srv::ControlGpioLed_Response msg_;
};

class Init_ControlGpioLed_Response_success
{
public:
  Init_ControlGpioLed_Response_success()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_ControlGpioLed_Response_error success(::my_custom_interfaces::srv::ControlGpioLed_Response::_success_type arg)
  {
    msg_.success = std::move(arg);
    return Init_ControlGpioLed_Response_error(msg_);
  }

private:
  ::my_custom_interfaces::srv::ControlGpioLed_Response msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::my_custom_interfaces::srv::ControlGpioLed_Response>()
{
  return my_custom_interfaces::srv::builder::Init_ControlGpioLed_Response_success();
}

}  // namespace my_custom_interfaces


namespace my_custom_interfaces
{

namespace srv
{

namespace builder
{

class Init_ControlGpioLed_Event_response
{
public:
  explicit Init_ControlGpioLed_Event_response(::my_custom_interfaces::srv::ControlGpioLed_Event & msg)
  : msg_(msg)
  {}
  ::my_custom_interfaces::srv::ControlGpioLed_Event response(::my_custom_interfaces::srv::ControlGpioLed_Event::_response_type arg)
  {
    msg_.response = std::move(arg);
    return std::move(msg_);
  }

private:
  ::my_custom_interfaces::srv::ControlGpioLed_Event msg_;
};

class Init_ControlGpioLed_Event_request
{
public:
  explicit Init_ControlGpioLed_Event_request(::my_custom_interfaces::srv::ControlGpioLed_Event & msg)
  : msg_(msg)
  {}
  Init_ControlGpioLed_Event_response request(::my_custom_interfaces::srv::ControlGpioLed_Event::_request_type arg)
  {
    msg_.request = std::move(arg);
    return Init_ControlGpioLed_Event_response(msg_);
  }

private:
  ::my_custom_interfaces::srv::ControlGpioLed_Event msg_;
};

class Init_ControlGpioLed_Event_info
{
public:
  Init_ControlGpioLed_Event_info()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_ControlGpioLed_Event_request info(::my_custom_interfaces::srv::ControlGpioLed_Event::_info_type arg)
  {
    msg_.info = std::move(arg);
    return Init_ControlGpioLed_Event_request(msg_);
  }

private:
  ::my_custom_interfaces::srv::ControlGpioLed_Event msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::my_custom_interfaces::srv::ControlGpioLed_Event>()
{
  return my_custom_interfaces::srv::builder::Init_ControlGpioLed_Event_info();
}

}  // namespace my_custom_interfaces

#endif  // MY_CUSTOM_INTERFACES__SRV__DETAIL__CONTROL_GPIO_LED__BUILDER_HPP_
