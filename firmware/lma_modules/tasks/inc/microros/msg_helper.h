#pragma once

// uROS2
#include <rcl/rcl.h>

// C std
#include <string.h>

// lma modules
#include "error_handling.h"

#define INIT_BUFFER_LIKE(x, capacity_)                        \
  do {                                                        \
    (x).capacity = capacity_;                                 \
    (x).data = pvPortMalloc(sizeof(*(x).data) * (capacity_)); \
    if ((x).data == NULL) {                                   \
      fatal_error("Failure in allocating memory");            \
    }                                                         \
    memset((x).data, 0, capacity_);                           \
    (x).size = 0;                                             \
  } while (0)

#define INIT_STRING_LIKE(x, capacity_, str_value_)            \
  do {                                                        \
    (x).capacity = capacity_;                                 \
    (x).data = pvPortMalloc(sizeof(*(x).data) * (capacity_)); \
    if ((x).data == NULL) {                                   \
      fatal_error("Failure in allocating memory");            \
    }                                                         \
    strncpy((x).data, str_value_, capacity_);                 \
    (x).size = strnlen((x).data, capacity_);                  \
  } while (0)

void ros2_strcpy(rosidl_runtime_c__String* tgt, char* source);
