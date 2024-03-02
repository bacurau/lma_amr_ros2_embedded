// Private includes.
// RTOS
#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "task.h"

// stdlib
#include <stdio.h>

// STM32
#include "main.h"

// Own code
#include "os_handles.h"
#include "shared_data.h"

/* USER CODE BEGIN Header_InitializeSystem */
/**
 * @brief Function implementing the InitializeSystemTask thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_InitializeSystem */
void initialize_system_task(void *argument) {
  /* USER CODE BEGIN InitializeSystem */

  // TODO: Initialize additional hardware, e.g. micro_sd_card

  // TODO: Load calibration data

  osMutexAcquire(callibrationVariablesMutexHandle, osWaitForever);
  // TODO: Send calibration data to Sensors Reading and Filtering Task
  // Write
  // callibration_variables
  osMutexRelease(callibrationVariablesMutexHandle);

  // Set initial Jetson status
  jetson_status.on_off = OFF;
  jetson_status.connection = DISCONECTED;

  // Communicate to the Jetson that ARM is on
  HAL_GPIO_WritePin(JETSON_POWER_GPIO_Port, JETSON_POWER_Pin, 1);

  // Weak up the other tasks using an Event Flag
  osEventFlagsSet(wakeUpEventFlagHandle, WAKE_UP_EVENT_FLAG);

  // This tasks finalizes after system initialization
  vTaskDelete(NULL);

  /* USER CODE END InitializeSystem */
}
