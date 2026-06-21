// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from pkg_03_services:srv/PowerInt.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "pkg_03_services/srv/power_int.hpp"


#ifndef PKG_03_SERVICES__SRV__DETAIL__POWER_INT__STRUCT_HPP_
#define PKG_03_SERVICES__SRV__DETAIL__POWER_INT__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__pkg_03_services__srv__PowerInt_Request __attribute__((deprecated))
#else
# define DEPRECATED__pkg_03_services__srv__PowerInt_Request __declspec(deprecated)
#endif

namespace pkg_03_services
{

namespace srv
{

// message struct
template<class ContainerAllocator>
struct PowerInt_Request_
{
  using Type = PowerInt_Request_<ContainerAllocator>;

  explicit PowerInt_Request_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->base = 0ull;
      this->exponent = 0ull;
    }
  }

  explicit PowerInt_Request_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    (void)_alloc;
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->base = 0ull;
      this->exponent = 0ull;
    }
  }

  // field types and members
  using _base_type =
    uint64_t;
  _base_type base;
  using _exponent_type =
    uint64_t;
  _exponent_type exponent;

  // setters for named parameter idiom
  Type & set__base(
    const uint64_t & _arg)
  {
    this->base = _arg;
    return *this;
  }
  Type & set__exponent(
    const uint64_t & _arg)
  {
    this->exponent = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    pkg_03_services::srv::PowerInt_Request_<ContainerAllocator> *;
  using ConstRawPtr =
    const pkg_03_services::srv::PowerInt_Request_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<pkg_03_services::srv::PowerInt_Request_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<pkg_03_services::srv::PowerInt_Request_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      pkg_03_services::srv::PowerInt_Request_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<pkg_03_services::srv::PowerInt_Request_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      pkg_03_services::srv::PowerInt_Request_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<pkg_03_services::srv::PowerInt_Request_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<pkg_03_services::srv::PowerInt_Request_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<pkg_03_services::srv::PowerInt_Request_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__pkg_03_services__srv__PowerInt_Request
    std::shared_ptr<pkg_03_services::srv::PowerInt_Request_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__pkg_03_services__srv__PowerInt_Request
    std::shared_ptr<pkg_03_services::srv::PowerInt_Request_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const PowerInt_Request_ & other) const
  {
    if (this->base != other.base) {
      return false;
    }
    if (this->exponent != other.exponent) {
      return false;
    }
    return true;
  }
  bool operator!=(const PowerInt_Request_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct PowerInt_Request_

// alias to use template instance with default allocator
using PowerInt_Request =
  pkg_03_services::srv::PowerInt_Request_<std::allocator<void>>;

// constant definitions

}  // namespace srv

}  // namespace pkg_03_services


#ifndef _WIN32
# define DEPRECATED__pkg_03_services__srv__PowerInt_Response __attribute__((deprecated))
#else
# define DEPRECATED__pkg_03_services__srv__PowerInt_Response __declspec(deprecated)
#endif

namespace pkg_03_services
{

namespace srv
{

// message struct
template<class ContainerAllocator>
struct PowerInt_Response_
{
  using Type = PowerInt_Response_<ContainerAllocator>;

  explicit PowerInt_Response_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->result = 0ull;
    }
  }

  explicit PowerInt_Response_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    (void)_alloc;
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->result = 0ull;
    }
  }

  // field types and members
  using _result_type =
    uint64_t;
  _result_type result;

  // setters for named parameter idiom
  Type & set__result(
    const uint64_t & _arg)
  {
    this->result = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    pkg_03_services::srv::PowerInt_Response_<ContainerAllocator> *;
  using ConstRawPtr =
    const pkg_03_services::srv::PowerInt_Response_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<pkg_03_services::srv::PowerInt_Response_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<pkg_03_services::srv::PowerInt_Response_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      pkg_03_services::srv::PowerInt_Response_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<pkg_03_services::srv::PowerInt_Response_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      pkg_03_services::srv::PowerInt_Response_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<pkg_03_services::srv::PowerInt_Response_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<pkg_03_services::srv::PowerInt_Response_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<pkg_03_services::srv::PowerInt_Response_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__pkg_03_services__srv__PowerInt_Response
    std::shared_ptr<pkg_03_services::srv::PowerInt_Response_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__pkg_03_services__srv__PowerInt_Response
    std::shared_ptr<pkg_03_services::srv::PowerInt_Response_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const PowerInt_Response_ & other) const
  {
    if (this->result != other.result) {
      return false;
    }
    return true;
  }
  bool operator!=(const PowerInt_Response_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct PowerInt_Response_

// alias to use template instance with default allocator
using PowerInt_Response =
  pkg_03_services::srv::PowerInt_Response_<std::allocator<void>>;

// constant definitions

}  // namespace srv

}  // namespace pkg_03_services


// Include directives for member types
// Member 'info'
#include "service_msgs/msg/detail/service_event_info__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__pkg_03_services__srv__PowerInt_Event __attribute__((deprecated))
#else
# define DEPRECATED__pkg_03_services__srv__PowerInt_Event __declspec(deprecated)
#endif

namespace pkg_03_services
{

namespace srv
{

// message struct
template<class ContainerAllocator>
struct PowerInt_Event_
{
  using Type = PowerInt_Event_<ContainerAllocator>;

  explicit PowerInt_Event_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : info(_init)
  {
    (void)_init;
  }

  explicit PowerInt_Event_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : info(_alloc, _init)
  {
    (void)_init;
  }

  // field types and members
  using _info_type =
    service_msgs::msg::ServiceEventInfo_<ContainerAllocator>;
  _info_type info;
  using _request_type =
    rosidl_runtime_cpp::BoundedVector<pkg_03_services::srv::PowerInt_Request_<ContainerAllocator>, 1, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<pkg_03_services::srv::PowerInt_Request_<ContainerAllocator>>>;
  _request_type request;
  using _response_type =
    rosidl_runtime_cpp::BoundedVector<pkg_03_services::srv::PowerInt_Response_<ContainerAllocator>, 1, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<pkg_03_services::srv::PowerInt_Response_<ContainerAllocator>>>;
  _response_type response;

  // setters for named parameter idiom
  Type & set__info(
    const service_msgs::msg::ServiceEventInfo_<ContainerAllocator> & _arg)
  {
    this->info = _arg;
    return *this;
  }
  Type & set__request(
    const rosidl_runtime_cpp::BoundedVector<pkg_03_services::srv::PowerInt_Request_<ContainerAllocator>, 1, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<pkg_03_services::srv::PowerInt_Request_<ContainerAllocator>>> & _arg)
  {
    this->request = _arg;
    return *this;
  }
  Type & set__response(
    const rosidl_runtime_cpp::BoundedVector<pkg_03_services::srv::PowerInt_Response_<ContainerAllocator>, 1, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<pkg_03_services::srv::PowerInt_Response_<ContainerAllocator>>> & _arg)
  {
    this->response = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    pkg_03_services::srv::PowerInt_Event_<ContainerAllocator> *;
  using ConstRawPtr =
    const pkg_03_services::srv::PowerInt_Event_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<pkg_03_services::srv::PowerInt_Event_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<pkg_03_services::srv::PowerInt_Event_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      pkg_03_services::srv::PowerInt_Event_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<pkg_03_services::srv::PowerInt_Event_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      pkg_03_services::srv::PowerInt_Event_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<pkg_03_services::srv::PowerInt_Event_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<pkg_03_services::srv::PowerInt_Event_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<pkg_03_services::srv::PowerInt_Event_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__pkg_03_services__srv__PowerInt_Event
    std::shared_ptr<pkg_03_services::srv::PowerInt_Event_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__pkg_03_services__srv__PowerInt_Event
    std::shared_ptr<pkg_03_services::srv::PowerInt_Event_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const PowerInt_Event_ & other) const
  {
    if (this->info != other.info) {
      return false;
    }
    if (this->request != other.request) {
      return false;
    }
    if (this->response != other.response) {
      return false;
    }
    return true;
  }
  bool operator!=(const PowerInt_Event_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct PowerInt_Event_

// alias to use template instance with default allocator
using PowerInt_Event =
  pkg_03_services::srv::PowerInt_Event_<std::allocator<void>>;

// constant definitions

}  // namespace srv

}  // namespace pkg_03_services

namespace pkg_03_services
{

namespace srv
{

struct PowerInt
{
  using Request = pkg_03_services::srv::PowerInt_Request;
  using Response = pkg_03_services::srv::PowerInt_Response;
  using Event = pkg_03_services::srv::PowerInt_Event;
};

}  // namespace srv

}  // namespace pkg_03_services

#endif  // PKG_03_SERVICES__SRV__DETAIL__POWER_INT__STRUCT_HPP_
