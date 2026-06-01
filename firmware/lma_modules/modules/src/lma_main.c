#include "lma_main.h"

#include <assert.h>

// LMA modules
#include "joystick_driver.h"
#include "log/log.h"
#include "tasks_init.h"
#include "usb_driver.h"

static const char TAG[] = "lma_main";

void lma_main_init(void) {
  (void)TAG;  // Disable warnings about unused variables.

  // First thing to do is initialize the logging module to allow everything
  // after this to use it.
  log_init();

  struct usb_device_driver driver = get_joystick_driver();
  assert(usb_driver_register_device_driver(&driver));
  usb_driver_init();

  tasks_init();

  LOG_INFO(TAG, "lma initialization finished", 0);
}
