#include "lma_main.h"

// LMA modules
#include "log/log.h"
#include "tasks_init.h"

static const char TAG[] = "lma_main";

void lma_main_init(void) {
  (void)TAG;  // Disable warnings about unused variables.

  // First thing to do is initialize the logging module to allow everything
  // after this to use it.
  log_init();

  tasks_init();

  LOG_INFO(TAG, "lma initialization finished", 0);
}
