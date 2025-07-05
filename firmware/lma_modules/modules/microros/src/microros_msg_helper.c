#include "microros/inc/msg_helper.h"

#include <stdio.h>
#include <string.h>

#include "error_handling.h"

void ros2_strcpy(rosidl_runtime_c__String* tgt, char* source) {
  if (tgt == NULL || source == NULL) {
    fatal_error("Invalid parameters");
  }
  uint32_t string_length = strnlen(source, tgt->capacity);
  strncpy(tgt->data, source, tgt->capacity);
  tgt->size = string_length;
}
