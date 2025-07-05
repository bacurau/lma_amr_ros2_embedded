#pragma once

// uROS2
#include <rcl/rcl.h>

// C std
#include <string.h>

// lma modules
#include "error_handling.h"
#include "rcutils/allocator.h"

#define ENSURE_OK(x)                               \
  do {                                             \
    if ((x) == RCL_RET_BAD_ALLOC) {                \
      fatal_error("Failure in allocating memory"); \
    } else if ((x) != RCL_RET_OK) {                \
      /* No real reason to exhaustively check */   \
      fatal_error("Return != OK");                 \
    }                                              \
  } while (0)

/**
 * @brief Allocate and zero a rosidl_runtime_c__String with a given capacity.
 *
 * @param[in,out] str      Pointer to the rosidl string to initialize. This
 *                         must be a valid pointer to an already-allocated
 *                         structure.
 * @param[in]     capacity Capacity to be allocated.
 *
 * @return `RCL_RET_OK` if successful,
 *         `RCL_RET_INVALID_ARGUMENT` if `str` is NULL or capacity is 0,
 *         `RCL_RET_BAD_ALLOC` if memory allocation fails.
 */
rcl_ret_t ros2_str_init_with_capacity(rosidl_runtime_c__String* str, size_t capacity);

/**
 * @brief Initialize a rosidl_runtime_c__String with a substring of given
 *        length.
 *
 * This function allocates memory and copies the first `n` characters from
 * `value` into the given rosidl string. It ensures null-termination and sets
 * the size and capacity accordingly.
 *
 * @param[in,out] str   Pointer to the rosidl string to initialize. This must
 *                      be a valid pointer to an already-allocated structure.
 * @param[in]     value Pointer to the C string to copy from. Must not be NULL.
 * @param[in]     n     Number of characters to copy (excluding null
 *                      terminator).
 *
 * @return `RCL_RET_OK` if successful,
 *         `RCL_RET_INVALID_ARGUMENT` if `str` or `value` is NULL,
 *         `RCL_RET_BAD_ALLOC` if memory allocation fails.
 */
rcl_ret_t ros2_str_init_from_n(rosidl_runtime_c__String* str, const char* value, size_t n);

/**
 * @brief Initialize a rosidl_runtime_c__String from a null-terminated C string.
 *
 * This is a convenience wrapper around `ros2_str_init_from_n`, using the full
 * length of the provided string (as determined by `strlen`).
 *
 * @param[in, out] str  Pointer to the rosidl string to initialize. This must
 *                      be a valid pointer to an already-allocated structure.
 * @param[in]      value Null-terminated C string to copy. Must not be NULL.
 *
 * @return `RCL_RET_OK` if successful,
 *         `RCL_RET_INVALID_ARGUMENT` if `value` is NULL,
 *         or any error that may be returned by `ros2_str_init_from_n`,
 */
rcl_ret_t ros2_str_init_from(rosidl_runtime_c__String* str, const char* value);

/**
 * @brief Copy a C string into an existing rosidl_runtime_c__String.
 *
 * Copies up to the capacity of `tgt`. If `allow_truncation` is false and the
 * string does not fit (including null terminator), an error is returned.
 *
 * @param[out] tgt              Target rosidl string buffer to copy into.
 * @param[in]  source           Null-terminated C string to copy. Must not be
 *                              NULL.
 * @param[in]  allow_truncation Whether truncation is allowed if the source
 *                              string is longer than the target capacity.
 *
 * @return `RCL_RET_OK` if successful,
 *         `RCL_RET_INVALID_ARGUMENT` if `tgt` or `source` is NULL,
 *         `RCL_RET_ERROR` if truncation is not allowed and the source string does not fit.
 */
rcl_ret_t ros2_strcpy(rosidl_runtime_c__String* tgt, const char* source, bool allow_truncation);

/**
 * @brief Initializes a type-erased ROS2 sequence with memory allocation.
 *
 * This function sets up a sequence structure using the default ROS2 allocator.
 * It allocates memory for the specified number of items and fills it with
 * zeroes. The allocated memory is assigned to the `data` field of the
 * sequence, and the `size` and `capacity` fields are set accordingly.
 *
 * @param[in,out] sequence     Pointer to a `type_erased_sequence` to be
 *                             initialized. This must be a valid pointer to an
 *                             already-allocated structure.
 * @param[in]     item_size    Size in bytes of each element in the sequence.
 * @param[in]     seq_capacity Number of elements to allocate space for.
 * @param[in]     seq_size     Number of valid elements the sequence should
 *                             initially contain.
 *
 * @return `RCL_RET_OK` if the sequence was successfully initialized.
 *         `RCL_RET_INVALID_ARGUMENT` if any argument is invalid (e.g., NULL
 *         pointer or 0 size).
 *         `RCL_RET_BAD_ALLOC` if memory allocation fails.
 */
rcl_ret_t ros2_init_sequence(void* sequence, size_t item_size, size_t seq_capacity, size_t seq_size);
