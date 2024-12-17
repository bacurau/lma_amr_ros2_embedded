// Private includes.
// RTOS
#include "FreeRTOS.h"
#include "cmsis_os2.h"

// ROS
#include "microros/inc/microros.h"

// STM32
#include "main.h"

// Own code
#include "os_flags.h"

/* USER CODE BEGIN Header_ROSCommunication */
/**
 * @brief  Function implementing the ROSCommunicationTask thread.
 * @param  argument: Not used
 * @retval None
 */
/* USER CODE END Header_ROSCommunication */
void ros_communication_task(void *argument) {
  /* USER CODE BEGIN ROSCommunication */

  // Wait for wakeUpEventFlag set by InitializeSystem task
  osEventFlagsWait(wakeUpEventFlagHandle, WAKE_UP_EVENT_FLAG, osFlagsNoClear,
                   osWaitForever);

  // micro-ros configuration and operation. This function must never exits
  microrosInit();

  /* Infinite loop */
  for (;;) {
    osDelay(1024);  // ERROR
  }
  /* USER CODE END ROSCommunication */
}
