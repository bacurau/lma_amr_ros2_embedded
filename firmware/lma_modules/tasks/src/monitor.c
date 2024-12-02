#include "monitor.h"

// Private includes.
#include "cmsis_os2.h"
#include "shared_data.h"
#include "tasks_parameters.h"

// C standard library
#include <stdbool.h>
#include <stdint.h>

struct tasks_things_t {
  osThreadId_t thread_id;
  uint32_t loop_start;
  uint32_t loop_end;
  uint32_t period_ticks;
  bool read;
};

struct task_data_t {
  const char *task_name;
  int32_t ticks_in_loop;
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
      tasks_things[i] = (struct tasks_things_t){NULL, 0, 0, 0, true};
    }
  }
  initialized = true;
  osKernelUnlock();
}

monitor_id_t subscribe(uint32_t period_ticks) {
  osKernelLock();
  if (!initialized) {
    initialize_array();
  }

  monitor_id_t id = subscribed_tasks;
  tasks_things[subscribed_tasks] = (struct tasks_things_t){
      .thread_id = osThreadGetId(), .loop_start = osKernelGetTickCount(), .period_ticks = period_ticks};
  tasks_data[subscribed_tasks] =
      (struct task_data_t){.task_name = osThreadGetName(osThreadGetId()), .ticks_in_loop = 0};
  subscribed_tasks++;

  osKernelUnlock();
  return id;
}

void loop_start(monitor_id_t id) { tasks_things[id].loop_start = osKernelGetTickCount(); }
void loop_end(monitor_id_t id) { tasks_things[id].loop_end = osKernelGetTickCount(); }

void monitor_task(void *argument) {
  // TODO remove used for testing
  static uint32_t last_report_time = 0;

  initialize_array();
  for (;;) {
    uint32_t current_time = osKernelGetTickCount();
    for (uint32_t i = 0; i < kMaxNumberOfTasks; i++) {
      struct tasks_things_t current_task = tasks_things[i];
      if (current_task.thread_id == NULL) {
        break;
      }

      uint32_t delta_time = current_time - current_task.loop_start;

      tasks_data[i].ticks_in_loop =
          // (current_task.loop_end - current_task.loop_start) * 100 / current_task.period_ticks;
          (current_task.loop_end - current_task.loop_start);

      tasks_data[i].ticks_in_loop =
          // (current_task.loop_end - current_task.loop_start) * 100 / current_task.period_ticks;
          (current_task.loop_end - current_task.loop_start);

      if (delta_time > current_task.period_ticks) {
        // TODO
        // __asm__("BKPT #0");
        if (osKernelGetTickCount() - last_report_time > ms_to_ticks(1000)) {
          last_report_time = osKernelGetTickCount();
          task_missed_deadline_name = tasks_data[i].task_name;
          task_missed_deadline_amount = delta_time;
          task_missed_deadline_sent = false;
        }
      }
    }
    osDelayUntil(current_time + kMonitorTaskDelayTicks);
  }
}
