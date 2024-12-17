#pragma once

#include <stdio.h>
#include <string.h>

#include "flash.h"

#define kErrorLenght (256)
extern char error_handling_internal_buffer[kErrorLenght];

#define debug_fatal_error(err_msg) \
  do {                             \
    __asm__("BKPT #0");            \
    while (1)                      \
      ;                            \
  } while (0)

#define release_fatal_error(err_msg)                                                                        \
  do {                                                                                                      \
    snprintf(error_handling_internal_buffer, kErrorLenght, "file %s, line %d, %s", __FILE_NAME__, __LINE__, \
             (err_msg));                                                                                    \
    error_handling_log_msg_in_flash(error_handling_internal_buffer,                                         \
                                    strnlen(error_handling_internal_buffer, kErrorLenght));                 \
    while (1)                                                                                               \
      ;                                                                                                     \
  } while (0)

/**
 * @brief In release mode, this macro will log the location where it's being
 *        called, and the message being passed to it. In debug mode it will
 *        simply call a break point.
 * 
 */
#define fatal_error(err_msg)        \
  do {                              \
    release_fatal_error((err_msg)); \
  } while (0)

/**
 * @brief Save a message of into the latest position in a circular buffer in
 *        flash.
 * 
 * @param msg String containing the message, can't be null.
 * @param n_bytes Size of the message.
 */
void error_handling_log_msg_in_flash(char* msg, uint32_t n_bytes);
