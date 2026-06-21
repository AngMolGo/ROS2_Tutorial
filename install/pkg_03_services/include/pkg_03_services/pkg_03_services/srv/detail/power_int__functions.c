// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from pkg_03_services:srv/PowerInt.idl
// generated code does not contain a copyright notice
#include "pkg_03_services/srv/detail/power_int__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"

bool
pkg_03_services__srv__PowerInt_Request__init(pkg_03_services__srv__PowerInt_Request * msg)
{
  if (!msg) {
    return false;
  }
  // base
  // exponent
  return true;
}

void
pkg_03_services__srv__PowerInt_Request__fini(pkg_03_services__srv__PowerInt_Request * msg)
{
  if (!msg) {
    return;
  }
  // base
  // exponent
}

bool
pkg_03_services__srv__PowerInt_Request__are_equal(const pkg_03_services__srv__PowerInt_Request * lhs, const pkg_03_services__srv__PowerInt_Request * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // base
  if (lhs->base != rhs->base) {
    return false;
  }
  // exponent
  if (lhs->exponent != rhs->exponent) {
    return false;
  }
  return true;
}

bool
pkg_03_services__srv__PowerInt_Request__copy(
  const pkg_03_services__srv__PowerInt_Request * input,
  pkg_03_services__srv__PowerInt_Request * output)
{
  if (!input || !output) {
    return false;
  }
  // base
  output->base = input->base;
  // exponent
  output->exponent = input->exponent;
  return true;
}

pkg_03_services__srv__PowerInt_Request *
pkg_03_services__srv__PowerInt_Request__create(void)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  pkg_03_services__srv__PowerInt_Request * msg = (pkg_03_services__srv__PowerInt_Request *)allocator.allocate(sizeof(pkg_03_services__srv__PowerInt_Request), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(pkg_03_services__srv__PowerInt_Request));
  bool success = pkg_03_services__srv__PowerInt_Request__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
pkg_03_services__srv__PowerInt_Request__destroy(pkg_03_services__srv__PowerInt_Request * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    pkg_03_services__srv__PowerInt_Request__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
pkg_03_services__srv__PowerInt_Request__Sequence__init(pkg_03_services__srv__PowerInt_Request__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  pkg_03_services__srv__PowerInt_Request * data = NULL;

  if (size) {
    data = (pkg_03_services__srv__PowerInt_Request *)allocator.zero_allocate(size, sizeof(pkg_03_services__srv__PowerInt_Request), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = pkg_03_services__srv__PowerInt_Request__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        pkg_03_services__srv__PowerInt_Request__fini(&data[i - 1]);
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
pkg_03_services__srv__PowerInt_Request__Sequence__fini(pkg_03_services__srv__PowerInt_Request__Sequence * array)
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
      pkg_03_services__srv__PowerInt_Request__fini(&array->data[i]);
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

pkg_03_services__srv__PowerInt_Request__Sequence *
pkg_03_services__srv__PowerInt_Request__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  pkg_03_services__srv__PowerInt_Request__Sequence * array = (pkg_03_services__srv__PowerInt_Request__Sequence *)allocator.allocate(sizeof(pkg_03_services__srv__PowerInt_Request__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = pkg_03_services__srv__PowerInt_Request__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
pkg_03_services__srv__PowerInt_Request__Sequence__destroy(pkg_03_services__srv__PowerInt_Request__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    pkg_03_services__srv__PowerInt_Request__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
pkg_03_services__srv__PowerInt_Request__Sequence__are_equal(const pkg_03_services__srv__PowerInt_Request__Sequence * lhs, const pkg_03_services__srv__PowerInt_Request__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!pkg_03_services__srv__PowerInt_Request__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
pkg_03_services__srv__PowerInt_Request__Sequence__copy(
  const pkg_03_services__srv__PowerInt_Request__Sequence * input,
  pkg_03_services__srv__PowerInt_Request__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(pkg_03_services__srv__PowerInt_Request);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    pkg_03_services__srv__PowerInt_Request * data =
      (pkg_03_services__srv__PowerInt_Request *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!pkg_03_services__srv__PowerInt_Request__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          pkg_03_services__srv__PowerInt_Request__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!pkg_03_services__srv__PowerInt_Request__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}


bool
pkg_03_services__srv__PowerInt_Response__init(pkg_03_services__srv__PowerInt_Response * msg)
{
  if (!msg) {
    return false;
  }
  // result
  return true;
}

void
pkg_03_services__srv__PowerInt_Response__fini(pkg_03_services__srv__PowerInt_Response * msg)
{
  if (!msg) {
    return;
  }
  // result
}

bool
pkg_03_services__srv__PowerInt_Response__are_equal(const pkg_03_services__srv__PowerInt_Response * lhs, const pkg_03_services__srv__PowerInt_Response * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // result
  if (lhs->result != rhs->result) {
    return false;
  }
  return true;
}

bool
pkg_03_services__srv__PowerInt_Response__copy(
  const pkg_03_services__srv__PowerInt_Response * input,
  pkg_03_services__srv__PowerInt_Response * output)
{
  if (!input || !output) {
    return false;
  }
  // result
  output->result = input->result;
  return true;
}

pkg_03_services__srv__PowerInt_Response *
pkg_03_services__srv__PowerInt_Response__create(void)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  pkg_03_services__srv__PowerInt_Response * msg = (pkg_03_services__srv__PowerInt_Response *)allocator.allocate(sizeof(pkg_03_services__srv__PowerInt_Response), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(pkg_03_services__srv__PowerInt_Response));
  bool success = pkg_03_services__srv__PowerInt_Response__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
pkg_03_services__srv__PowerInt_Response__destroy(pkg_03_services__srv__PowerInt_Response * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    pkg_03_services__srv__PowerInt_Response__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
pkg_03_services__srv__PowerInt_Response__Sequence__init(pkg_03_services__srv__PowerInt_Response__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  pkg_03_services__srv__PowerInt_Response * data = NULL;

  if (size) {
    data = (pkg_03_services__srv__PowerInt_Response *)allocator.zero_allocate(size, sizeof(pkg_03_services__srv__PowerInt_Response), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = pkg_03_services__srv__PowerInt_Response__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        pkg_03_services__srv__PowerInt_Response__fini(&data[i - 1]);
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
pkg_03_services__srv__PowerInt_Response__Sequence__fini(pkg_03_services__srv__PowerInt_Response__Sequence * array)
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
      pkg_03_services__srv__PowerInt_Response__fini(&array->data[i]);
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

pkg_03_services__srv__PowerInt_Response__Sequence *
pkg_03_services__srv__PowerInt_Response__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  pkg_03_services__srv__PowerInt_Response__Sequence * array = (pkg_03_services__srv__PowerInt_Response__Sequence *)allocator.allocate(sizeof(pkg_03_services__srv__PowerInt_Response__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = pkg_03_services__srv__PowerInt_Response__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
pkg_03_services__srv__PowerInt_Response__Sequence__destroy(pkg_03_services__srv__PowerInt_Response__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    pkg_03_services__srv__PowerInt_Response__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
pkg_03_services__srv__PowerInt_Response__Sequence__are_equal(const pkg_03_services__srv__PowerInt_Response__Sequence * lhs, const pkg_03_services__srv__PowerInt_Response__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!pkg_03_services__srv__PowerInt_Response__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
pkg_03_services__srv__PowerInt_Response__Sequence__copy(
  const pkg_03_services__srv__PowerInt_Response__Sequence * input,
  pkg_03_services__srv__PowerInt_Response__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(pkg_03_services__srv__PowerInt_Response);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    pkg_03_services__srv__PowerInt_Response * data =
      (pkg_03_services__srv__PowerInt_Response *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!pkg_03_services__srv__PowerInt_Response__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          pkg_03_services__srv__PowerInt_Response__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!pkg_03_services__srv__PowerInt_Response__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}


// Include directives for member types
// Member `info`
#include "service_msgs/msg/detail/service_event_info__functions.h"
// Member `request`
// Member `response`
// already included above
// #include "pkg_03_services/srv/detail/power_int__functions.h"

bool
pkg_03_services__srv__PowerInt_Event__init(pkg_03_services__srv__PowerInt_Event * msg)
{
  if (!msg) {
    return false;
  }
  // info
  if (!service_msgs__msg__ServiceEventInfo__init(&msg->info)) {
    pkg_03_services__srv__PowerInt_Event__fini(msg);
    return false;
  }
  // request
  if (!pkg_03_services__srv__PowerInt_Request__Sequence__init(&msg->request, 0)) {
    pkg_03_services__srv__PowerInt_Event__fini(msg);
    return false;
  }
  // response
  if (!pkg_03_services__srv__PowerInt_Response__Sequence__init(&msg->response, 0)) {
    pkg_03_services__srv__PowerInt_Event__fini(msg);
    return false;
  }
  return true;
}

void
pkg_03_services__srv__PowerInt_Event__fini(pkg_03_services__srv__PowerInt_Event * msg)
{
  if (!msg) {
    return;
  }
  // info
  service_msgs__msg__ServiceEventInfo__fini(&msg->info);
  // request
  pkg_03_services__srv__PowerInt_Request__Sequence__fini(&msg->request);
  // response
  pkg_03_services__srv__PowerInt_Response__Sequence__fini(&msg->response);
}

bool
pkg_03_services__srv__PowerInt_Event__are_equal(const pkg_03_services__srv__PowerInt_Event * lhs, const pkg_03_services__srv__PowerInt_Event * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // info
  if (!service_msgs__msg__ServiceEventInfo__are_equal(
      &(lhs->info), &(rhs->info)))
  {
    return false;
  }
  // request
  if (!pkg_03_services__srv__PowerInt_Request__Sequence__are_equal(
      &(lhs->request), &(rhs->request)))
  {
    return false;
  }
  // response
  if (!pkg_03_services__srv__PowerInt_Response__Sequence__are_equal(
      &(lhs->response), &(rhs->response)))
  {
    return false;
  }
  return true;
}

bool
pkg_03_services__srv__PowerInt_Event__copy(
  const pkg_03_services__srv__PowerInt_Event * input,
  pkg_03_services__srv__PowerInt_Event * output)
{
  if (!input || !output) {
    return false;
  }
  // info
  if (!service_msgs__msg__ServiceEventInfo__copy(
      &(input->info), &(output->info)))
  {
    return false;
  }
  // request
  if (!pkg_03_services__srv__PowerInt_Request__Sequence__copy(
      &(input->request), &(output->request)))
  {
    return false;
  }
  // response
  if (!pkg_03_services__srv__PowerInt_Response__Sequence__copy(
      &(input->response), &(output->response)))
  {
    return false;
  }
  return true;
}

pkg_03_services__srv__PowerInt_Event *
pkg_03_services__srv__PowerInt_Event__create(void)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  pkg_03_services__srv__PowerInt_Event * msg = (pkg_03_services__srv__PowerInt_Event *)allocator.allocate(sizeof(pkg_03_services__srv__PowerInt_Event), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(pkg_03_services__srv__PowerInt_Event));
  bool success = pkg_03_services__srv__PowerInt_Event__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
pkg_03_services__srv__PowerInt_Event__destroy(pkg_03_services__srv__PowerInt_Event * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    pkg_03_services__srv__PowerInt_Event__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
pkg_03_services__srv__PowerInt_Event__Sequence__init(pkg_03_services__srv__PowerInt_Event__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  pkg_03_services__srv__PowerInt_Event * data = NULL;

  if (size) {
    data = (pkg_03_services__srv__PowerInt_Event *)allocator.zero_allocate(size, sizeof(pkg_03_services__srv__PowerInt_Event), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = pkg_03_services__srv__PowerInt_Event__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        pkg_03_services__srv__PowerInt_Event__fini(&data[i - 1]);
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
pkg_03_services__srv__PowerInt_Event__Sequence__fini(pkg_03_services__srv__PowerInt_Event__Sequence * array)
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
      pkg_03_services__srv__PowerInt_Event__fini(&array->data[i]);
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

pkg_03_services__srv__PowerInt_Event__Sequence *
pkg_03_services__srv__PowerInt_Event__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  pkg_03_services__srv__PowerInt_Event__Sequence * array = (pkg_03_services__srv__PowerInt_Event__Sequence *)allocator.allocate(sizeof(pkg_03_services__srv__PowerInt_Event__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = pkg_03_services__srv__PowerInt_Event__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
pkg_03_services__srv__PowerInt_Event__Sequence__destroy(pkg_03_services__srv__PowerInt_Event__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    pkg_03_services__srv__PowerInt_Event__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
pkg_03_services__srv__PowerInt_Event__Sequence__are_equal(const pkg_03_services__srv__PowerInt_Event__Sequence * lhs, const pkg_03_services__srv__PowerInt_Event__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!pkg_03_services__srv__PowerInt_Event__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
pkg_03_services__srv__PowerInt_Event__Sequence__copy(
  const pkg_03_services__srv__PowerInt_Event__Sequence * input,
  pkg_03_services__srv__PowerInt_Event__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(pkg_03_services__srv__PowerInt_Event);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    pkg_03_services__srv__PowerInt_Event * data =
      (pkg_03_services__srv__PowerInt_Event *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!pkg_03_services__srv__PowerInt_Event__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          pkg_03_services__srv__PowerInt_Event__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!pkg_03_services__srv__PowerInt_Event__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
