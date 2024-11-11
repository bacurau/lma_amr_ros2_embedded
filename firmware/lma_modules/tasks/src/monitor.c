#include "monitor.h"

// Private includes.
#include "cmsis_os2.h"
#include "tasks_parameters.h"

// C standard library
#include <stdbool.h>
#include <stdint.h>

struct tasks_things_t {
  osThreadId_t thread_id;
  uint32_t *last_active_time;
  uint32_t period_ticks;
};

struct task_data_t {
  const char *task_name;
  int32_t used_percentage;
};

static struct tasks_things_t tasks_things[kMaxNumberOfTasks];
static struct task_data_t tasks_data[kMaxNumberOfTasks];
static bool initialized = false;
static uint32_t subscribed_tasks = 0;

void initialize_array() {
  // This is a critical section
  osKernelLock();
  if (initialized == false) {
    for (uint32_t i = 0; i < kMaxNumberOfTasks; i++) {
      tasks_things[i] = (struct tasks_things_t){NULL, NULL, 0};
    }
  }
  initialized = true;
  osKernelUnlock();
}

void subscribe(uint32_t *last_active_time_addrs, uint32_t period_ticks) {
  osKernelLock();
  if (!initialized) {
    initialize_array();
  }
  tasks_things[subscribed_tasks] = (struct tasks_things_t){
      .thread_id = osThreadGetId(), .last_active_time = last_active_time_addrs, .period_ticks = period_ticks};
  tasks_data[subscribed_tasks] =
      (struct task_data_t){.task_name = osThreadGetName(osThreadGetId()), .used_percentage = 0};
  subscribed_tasks++;

  osKernelUnlock();
}

void monitor_task(void *argument) {
  initialize_array();
  for (;;) {
    uint32_t current_time = osKernelGetTickCount();
    for (uint32_t i = 0; i < kMaxNumberOfTasks; i++) {
      struct tasks_things_t current_task = tasks_things[i];
      if (current_task.thread_id == NULL) {
        break;
      }

      uint32_t delta_time = current_time - *(current_task.last_active_time);

      tasks_data[i].used_percentage =
          ((current_task.period_ticks - delta_time) * 100) / current_task.period_ticks;

      if (delta_time > current_task.period_ticks) {
        // TODO
        __asm__("BKPT #0");
      }
    }
    osDelayUntil(current_time + kMonitorTaskDelayTicks);
  }
}
