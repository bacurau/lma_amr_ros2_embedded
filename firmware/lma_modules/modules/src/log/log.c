#include "log/log.h"

// C standard library
#include <stddef.h>
#include <stdint.h>

// LMA modules
#include "log/log_rtt.h"

const char TAG[] = "log";

void log_init(void) {
  (void)TAG;  // Disable warnings about unused variables.

  // This is very straight forward.
  log_rtt_init();
  LOG_INFO(TAG, "Logging initialized", 0);
}