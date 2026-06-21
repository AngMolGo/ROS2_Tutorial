// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from pkg_04_msgs:msg/Promedio.idl
// generated code does not contain a copyright notice
#include "pkg_04_msgs/msg/detail/promedio__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `msg`
#include "rosidl_runtime_c/string_functions.h"
// Member `enteros`
#include "rosidl_runtime_c/primitives_sequence_functions.h"

bool
pkg_04_msgs__msg__Promedio__init(pkg_04_msgs__msg__Promedio * msg)
{
  if (!msg) {
    return false;
  }
  // promedio
  // msg
  if (!rosidl_runtime_c__String__init(&msg->msg)) {
    pkg_04_msgs__msg__Promedio__fini(msg);
    return false;
  }
  // enteros
  if (!rosidl_runtime_c__int32__Sequence__init(&msg->enteros, 0)) {
    pkg_04_msgs__msg__Promedio__fini(msg);
    return false;
  }
  return true;
}

void
pkg_04_msgs__msg__Promedio__fini(pkg_04_msgs__msg__Promedio * msg)
{
  if (!msg) {
    return;
  }
  // promedio
  // msg
  rosidl_runtime_c__String__fini(&msg->msg);
  // enteros
  rosidl_runtime_c__int32__Sequence__fini(&msg->enteros);
}

bool
pkg_04_msgs__msg__Promedio__are_equal(const pkg_04_msgs__msg__Promedio * lhs, const pkg_04_msgs__msg__Promedio * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // promedio
  if (lhs->promedio != rhs->promedio) {
    return false;
  }
  // msg
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->msg), &(rhs->msg)))
  {
    return false;
  }
  // enteros
  if (!rosidl_runtime_c__int32__Sequence__are_equal(
      &(lhs->enteros), &(rhs->enteros)))
  {
    return false;
  }
  return true;
}

bool
pkg_04_msgs__msg__Promedio__copy(
  const pkg_04_msgs__msg__Promedio * input,
  pkg_04_msgs__msg__Promedio * output)
{
  if (!input || !output) {
    return false;
  }
  // promedio
  output->promedio = input->promedio;
  // msg
  if (!rosidl_runtime_c__String__copy(
      &(input->msg), &(output->msg)))
  {
    return false;
  }
  // enteros
  if (!rosidl_runtime_c__int32__Sequence__copy(
      &(input->enteros), &(output->enteros)))
  {
    return false;
  }
  return true;
}

pkg_04_msgs__msg__Promedio *
pkg_04_msgs__msg__Promedio__create(void)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  pkg_04_msgs__msg__Promedio * msg = (pkg_04_msgs__msg__Promedio *)allocator.allocate(sizeof(pkg_04_msgs__msg__Promedio), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(pkg_04_msgs__msg__Promedio));
  bool success = pkg_04_msgs__msg__Promedio__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
pkg_04_msgs__msg__Promedio__destroy(pkg_04_msgs__msg__Promedio * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    pkg_04_msgs__msg__Promedio__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
pkg_04_msgs__msg__Promedio__Sequence__init(pkg_04_msgs__msg__Promedio__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  pkg_04_msgs__msg__Promedio * data = NULL;

  if (size) {
    data = (pkg_04_msgs__msg__Promedio *)allocator.zero_allocate(size, sizeof(pkg_04_msgs__msg__Promedio), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = pkg_04_msgs__msg__Promedio__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        pkg_04_msgs__msg__Promedio__fini(&data[i - 1]);
      }
      allocator.deallocate(data, allocator.state);
      return false;
    }
  }
  array->data = data;
  array->size = size;
  array->capacity = size;
  return true;
}

void
pkg_04_msgs__msg__Promedio__Sequence__fini(pkg_04_msgs__msg__Promedio__Sequence * array)
{
  if (!array) {
    return;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();

  if (array->data) {
    // ensure that data and capacity values are consistent
    assert(array->capacity > 0);
    // finalize all array elements
    for (size_t i = 0; i < array->capacity; ++i) {
      pkg_04_msgs__msg__Promedio__fini(&array->data[i]);
    }
    allocator.deallocate(array->data, allocator.state);
    array->data = NULL;
    array->size = 0;
    array->capacity = 0;
  } else {
    // ensure that data, size, and capacity values are consistent
    assert(0 == array->size);
    assert(0 == array->capacity);
  }
}

pkg_04_msgs__msg__Promedio__Sequence *
pkg_04_msgs__msg__Promedio__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  pkg_04_msgs__msg__Promedio__Sequence * array = (pkg_04_msgs__msg__Promedio__Sequence *)allocator.allocate(sizeof(pkg_04_msgs__msg__Promedio__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = pkg_04_msgs__msg__Promedio__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
pkg_04_msgs__msg__Promedio__Sequence__destroy(pkg_04_msgs__msg__Promedio__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    pkg_04_msgs__msg__Promedio__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
pkg_04_msgs__msg__Promedio__Sequence__are_equal(const pkg_04_msgs__msg__Promedio__Sequence * lhs, const pkg_04_msgs__msg__Promedio__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!pkg_04_msgs__msg__Promedio__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
pkg_04_msgs__msg__Promedio__Sequence__copy(
  const pkg_04_msgs__msg__Promedio__Sequence * input,
  pkg_04_msgs__msg__Promedio__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(pkg_04_msgs__msg__Promedio);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    pkg_04_msgs__msg__Promedio * data =
      (pkg_04_msgs__msg__Promedio *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!pkg_04_msgs__msg__Promedio__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          pkg_04_msgs__msg__Promedio__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!pkg_04_msgs__msg__Promedio__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
