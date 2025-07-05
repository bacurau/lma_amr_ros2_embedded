#include "microros/inc/microros_msg_helper.h"

// C standard library
#include <stdio.h>
#include <string.h>

// ROS2 libraries
#include "rcl/types.h"
#include "rcutils/allocator.h"

// LMA modules
#include "error_handling.h"

/**
 * @brief A type-erased structure representing a ROS2 Sequence message.
 *
 * This structure mimics the common layout used in ROS2-generated sequence
 * message types, which consist of a dynamically allocated array, a size
 * indicating the number of valid elements, and a capacity indicating the
 * number of allocated elements.
 *
 * This is intended for internal use only and assumes the layout will not
 * be disrupted by compiler-specific behaviors.
 */
struct type_erased_sequence {
  void* data;       ///< Pointer to the first element in the sequence.
  size_t size;      ///< Number of valid elements in the sequence.
  size_t capacity;  ///< Total allocated elements in the sequence.
};

// public functions
rcl_ret_t ros2_str_init_with_capacity(rosidl_runtime_c__String* str, size_t capacity) {
  if (!str || !capacity) {
    return RCL_RET_INVALID_ARGUMENT;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  char* data = allocator.zero_allocate(capacity, sizeof(*str->data), allocator.state);
  if (!data) {
    return RCL_RET_BAD_ALLOC;
  }
  str->data = data;
  str->capacity = capacity;

  return RCL_RET_OK;
}

rcl_ret_t ros2_str_init_from_n(rosidl_runtime_c__String* str, const char* value, size_t n) {
  // a NULL value is not valid
  if (!str || !value) {
    return RCL_RET_INVALID_ARGUMENT;
  }

  rcl_ret_t ret = ros2_str_init_with_capacity(str, n + 1);
  if (ret != RCL_RET_OK) {
    return ret;
  }

  memcpy(str->data, value, n);
  str->data[n] = '\0';
  str->size = n;

  return RCL_RET_OK;
}

rcl_ret_t ros2_str_init_from(rosidl_runtime_c__String* str, const char* value) {
  if (!value) {
    // strlen is not defined for nullptr
    return RCL_RET_INVALID_ARGUMENT;
  }
  return ros2_str_init_from_n(str, value, strlen(value));
}

rcl_ret_t ros2_strcpy(rosidl_runtime_c__String* tgt, const char* source, bool allow_truncation) {
  if (tgt == NULL || source == NULL) {
    return RCL_RET_INVALID_ARGUMENT;
  }

  size_t source_len = strnlen(source, tgt->capacity);

  // Check if the target has enough capacity (including null terminator)
  if (allow_truncation && (source_len + 1 > tgt->capacity)) {
    return RCL_RET_ERROR;  // There is no better error code for this.
  }

  // Copy string. May be truncated
  memcpy(tgt->data, source, source_len);
  tgt->data[source_len] = '\0';

  tgt->size = source_len;  // size excludes null terminator

  return RCL_RET_OK;
}

rcl_ret_t ros2_init_sequence(void* sequence, size_t item_size, size_t seq_capacity, size_t seq_size) {
  if (!sequence || !seq_size || !item_size) {
    return RCL_RET_INVALID_ARGUMENT;
  }

  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  void* data = (rosidl_runtime_c__String*)allocator.zero_allocate(seq_capacity, item_size, allocator.state);
  if (!data) {
    return RCL_RET_BAD_ALLOC;
  }

  struct type_erased_sequence* erased_sequence = (struct type_erased_sequence*)sequence;

  erased_sequence->data = data;
  erased_sequence->size = seq_size;
  erased_sequence->capacity = seq_capacity;
  return RCL_RET_OK;
}
