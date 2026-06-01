#include "queue_overwrite.h"

#include <log/log.h>

// C standard library.
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// CMSIS
#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "task.h"

osStatus_t queue_overwrite_write(osMessageQueueId_t mq_id, void *const data, void *drop_scratch_space_ptr,
                                 bool *overwritten) {
  if (data == NULL || drop_scratch_space_ptr == NULL) {
    return osErrorParameter;
  }

  osStatus_t status;

  bool is_irq = __get_IPSR();
  uint32_t old_mask;

  // The critical section isn't much of a problem, since a osMessageQueueGet
  // and osMessageQueuePut, already require critical sections to work, it isn't
  // much of a added overhead.
  if (is_irq) {
    old_mask = taskENTER_CRITICAL_FROM_ISR();
  } else {
    taskENTER_CRITICAL();
  }

  if (osMessageQueueGetSpace(mq_id) == 0) {
    if (overwritten != NULL) {
      *overwritten = true;
    }
    // Drain the queue if it is full.
    status = osMessageQueueGet(mq_id, drop_scratch_space_ptr, 0, 0);
    if (status != osOK) {
      // We are in a critical section, there can't be any race conditions here.
      assert(false);
    }
  } else {
    if (overwritten != NULL) {
      *overwritten = false;
    }
  }

  status = osMessageQueuePut(mq_id, data, 0, 0);
  if (status != osOK) {
    // We guaranteed that there was space earlier, it can't fail.
    assert(false);
  }

  if (is_irq) {
    taskEXIT_CRITICAL_FROM_ISR(old_mask);
  } else {
    taskEXIT_CRITICAL();
  }

  return status;
}