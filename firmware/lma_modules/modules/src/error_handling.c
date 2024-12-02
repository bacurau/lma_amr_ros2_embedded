
// C std
#include <stdio.h>

// lma modules
#include "error_handling.h"
#include "flash.h"
#include "utils.h"

#define kMaxErrors (5)

typedef char error_str_t[kErrorLenght];

char error_handling_internal_buffer[kErrorLenght];

struct flash_error_section {
  size_t head;
  size_t tail;
  // TODO adding padding here of one sector might increase speed and decrease FLASH wear
  error_str_t buffer[kMaxErrors];
};

static const struct flash_error_section *get_base_address() {
  return (const struct flash_error_section *)kFlashBank2StartAddrs;
}

/**
 * @brief This function writes a message on the head of a circular buffer
 *        stored in flash reserved for post mortem analysis. The message might
 *        be truncated if it surpasses the size allocated in the error handling
 *        module reserved for each error message.
 *
 * @param msg Pointer to a string containing the message to be stored.
 * @param n_bytes Number of bytes in the message
 */
void error_handling_log_msg_in_flash(char *msg, uint32_t n_bytes) {
  // Get the structure in the flash memory.
  const struct flash_error_section *fe = get_base_address();

  uint32_t head = fe->head;
  // Since the default value for flash is 0xFFFFFFFF, the head might start at
  // an invalide address.
  if (head >= kMaxErrors) {
    head = 0;
  }

  // Clamp the value to the maximum allowed in the module.
  n_bytes = min(n_bytes, kErrorLenght);

  // Write the message on the head of the circular buffer.
  flash_write_data((uint8_t *)&fe->buffer[head], (uint8_t *)msg, n_bytes);

  // Compute the new head position.
  uint32_t new_head = (head + 1) % kMaxErrors;

  // Write the new head into the flash memory.
  flash_write_data((uint8_t *)&fe->head, (uint8_t *)&new_head, sizeof new_head);
}
