#include "cmsis_os2.h"
#include "tusb.h"  // IWYU pragma: keep

void tusb_task(void* args) {
  (void)args;

  for (;;) {
    tuh_task();
    // Should we take into account the bInterval from the Endpoint Descriptors?
    osDelay(1);
  }
}
