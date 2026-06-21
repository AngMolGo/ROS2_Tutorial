// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from pkg_04_msgs:msg/Promedio.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "pkg_04_msgs/msg/promedio.hpp"


#ifndef PKG_04_MSGS__MSG__DETAIL__PROMEDIO__STRUCT_HPP_
#define PKG_04_MSGS__MSG__DETAIL__PROMEDIO__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__pkg_04_msgs__msg__Promedio __attribute__((deprecated))
#else
# define DEPRECATED__pkg_04_msgs__msg__Promedio __declspec(deprecated)
#endif

namespace pkg_04_msgs
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct Promedio_
{
  using Type = Promedio_<ContainerAllocator>;

  explicit Promedio_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->promedio = 0.0f;
      this->msg = "";
    }
  }

  explicit Promedio_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : msg(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->promedio = 0.0f;
      this->msg = "";
    }
  }

  // field types and members
  using _promedio_type =
    float;
  _promedio_type promedio;
  using _msg_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _msg_type msg;
  using _enteros_type =
    std::vector<int32_t, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<int32_t>>;
  _enteros_type enteros;

  // setters for named parameter idiom
  Type & set__promedio(
    const float & _arg)
  {
    this->promedio = _arg;
    return *this;
  }
  Type & set__msg(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->msg = _arg;
    return *this;
  }
  Type & set__enteros(
    const std::vector<int32_t, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<int32_t>> & _arg)
  {
    this->enteros = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    pkg_04_msgs::msg::Promedio_<ContainerAllocator> *;
  using ConstRawPtr =
    const pkg_04_msgs::msg::Promedio_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<pkg_04_msgs::msg::Promedio_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<pkg_04_msgs::msg::Promedio_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      pkg_04_msgs::msg::Promedio_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<pkg_04_msgs::msg::Promedio_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      pkg_04_msgs::msg::Promedio_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<pkg_04_msgs::msg::Promedio_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<pkg_04_msgs::msg::Promedio_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<pkg_04_msgs::msg::Promedio_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__pkg_04_msgs__msg__Promedio
    std::shared_ptr<pkg_04_msgs::msg::Promedio_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__pkg_04_msgs__msg__Promedio
    std::shared_ptr<pkg_04_msgs::msg::Promedio_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const Promedio_ & other) const
  {
    if (this->promedio != other.promedio) {
      return false;
    }
    if (this->msg != other.msg) {
      return false;
    }
    if (this->enteros != other.enteros) {
      return false;
    }
    return true;
  }
  bool operator!=(const Promedio_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct Promedio_

// alias to use template instance with default allocator
using Promedio =
  pkg_04_msgs::msg::Promedio_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace pkg_04_msgs

#endif  // PKG_04_MSGS__MSG__DETAIL__PROMEDIO__STRUCT_HPP_
