// Private includes.
// RTOS
#include "FreeRTOS.h"
#include "cmsis_os2.h"

// stdlib
#include <stdio.h>

// STM32
#include "dac.h"
#include "main.h"
#include "usart.h"

// Own code
#include "monitor.h"
#include "motors_controller.h"
#include "os_flags.h"
#include "shared_data.h"
#include "tasks_parameters.h"

// TODO change this to defines rename this
// extern UART_HandleTypeDef huart1; // left motor
// extern UART_HandleTypeDef huart6; // right motor
// extern DAC_HandleTypeDef hdac1; // DAC for alternative motors controller

/**
 * @brief Function implementing the MotorControllerTask thread.
 * @param argument: Not used
 * @retval None
 */
void motors_controller_task(void *argument) {
  // Stores the thread flags
  uint32_t threadFlags;

  unsigned int uiMotorHisteresys = 0;

  // Wait for wakeUpEventFlag set by InitializeSystem task
  osEventFlagsWait(wakeUpEventFlagHandle, WAKE_UP_EVENT_FLAG, osFlagsNoClear,
                   osWaitForever);

  // Enable motors voltage
  HAL_GPIO_WritePin(ARM_ENABLE_M1_GPIO_Port, ARM_ENABLE_M1_Pin,
                    1);  // Acione Rele 01 do motor 01
  osDelay(500);  // aguarde 500 ms para acionamento do motor 02 "Evitar picos de
                 // corrente simultanea"
  HAL_GPIO_WritePin(ARM_ENABLE_M2_GPIO_Port, ARM_ENABLE_M2_Pin,
                    1);  // Acione o Rele 02 do motor 02
  osDelay(500);  // Aguarde 500 ms para estabilização da tensão no motor 02

  // Initialize the motors communication
  motorsInit(&huart6, &huart1, &hdac1, MOTOR1_EN_GPIO_Port, MOTOR1_EN_Pin,
             MOTOR1_DIR_GPIO_Port, MOTOR1_DIR_Pin, MOTOR2_EN_GPIO_Port,
             MOTOR2_EN_Pin, MOTOR2_DIR_GPIO_Port, MOTOR2_DIR_Pin);

  monitor_id_t monitor_id = subscribe(kMotorControllerTaskDelayTicks);

  /* Infinite loop */
  for (;;) {
    // Wait for a motor command for 5*PUBLISHER_PERIOD_MS
    loop_end(monitor_id);
    threadFlags =
        osThreadFlagsWait(MOTOR_CONTROLLER_NEW_COMMAND, osFlagsWaitAny, kMotorControllerTaskDelayTicks);
    loop_start(monitor_id);

    // If a command is received before timeout send this command to the motors
    if (threadFlags == MOTOR_CONTROLLER_NEW_COMMAND) {
      if (motor_cmd.leftWheel == 0 && motor_cmd.rightWheel == 0) {
        if (++uiMotorHisteresys > MOTOR_MUSIC_HISTERESYS_TIEMOUT) {
          uiMotorHisteresys = 0;
          HAL_GPIO_WritePin(RELE_AUX_1_GPIO_Port, RELE_AUX_1_Pin, 0);
        }
      } else {
        // if(system_mode_status.mode == ROS)
        {
          uiMotorHisteresys = 0;
          HAL_GPIO_WritePin(RELE_AUX_1_GPIO_Port, RELE_AUX_1_Pin, 1);
        }
      }

      motor_cmd.read = READ;
      motorsControl(motor_cmd.leftWheel, motor_cmd.rightWheel, motor_cmd.cmd);
    }
    // If a command is not received before timeout stop the motors immediately
    else if (threadFlags == MOTOR_CONTROLLER_FLAG_TIMEOUT) {
      // HAL_GPIO_WritePin(RELE_AUX_1_GPIO_Port, RELE_AUX_1_Pin, 0);

      motorsControl(0, 0, STOP_CMD);
    }
    // If an unknown error occurs
    else {
      printf("Error putting cmd_vel in the queue (line %d)\n", __LINE__);
      Error_Handler();
    }
  }
}
