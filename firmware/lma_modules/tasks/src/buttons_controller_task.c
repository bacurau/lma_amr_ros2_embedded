// Private includes.
// RTOS
#include "FreeRTOS.h"
#include "cmsis_os2.h"

// stdlib
#include <stdio.h>

// STM32
#include "usart.h"

// Own code
#include "os_handles.h"
#include "shared_data.h"

/* USER CODE BEGIN Header_ButtonsController */
/**
 * @brief Function implementing the ButtonsControllerTask thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_ButtonsController */
void buttons_controller_task(void *argument) {
  /* USER CODE BEGIN ButtonsController */
  float fMaxSpeed = DEFAULT_SPEED, fLongitudinalSpeed, fRightSpeed, fLeftSpeed,
        fAbsAnalog_R_Y, fAbsAnalog_R_X, fLateral_Speed;
  char cOld_Bt_LB = 0, cOld_Bt_RB = 0;

  uint32_t threadFlags;

  // Wait for wakeUpEventFlag set by InitializeSystem task
  osEventFlagsWait(wakeUpEventFlagHandle, WAKE_UP_EVENT_FLAG, osFlagsNoClear,
                   osWaitForever);

  HAL_UART_Receive_IT(&huart5, &ucRXBuff, 1);

  /* Infinite loop */
  for (;;) {
    // check if there is a new message from local interface
    threadFlags = osThreadFlagsWait(LOCAL_INTERFACE_EVENT, osFlagsWaitAny,
                                    TICKS_LOCAL_INTERFACE_WAIT_PERIOD);

    // Turn the buffer off
    HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, 0);

    // if the joystick has changed it status
    if (threadFlags == JOYSTICK_EVENT) {
      joystick_state.read = READ;

      HAL_GPIO_TogglePin(LD3_GPIO_Port, LD3_Pin);

      // CALCULATE THE MAXIMUM SPEED

      // If LB and RB are pressed together the speed is configured to
      // DEFAULT_SPEED
      if (joystick_state.fBt_LB && joystick_state.fBt_RB) {
        fMaxSpeed = DEFAULT_SPEED;
      }
      // LB decrease the speed and RB increser the speed
      // The increment/decrement step is defined in SPEED_INCREMENT
      // The maximum and minimum speed is defined in MAXIMUM_SPEED and
      // MINIMUM_SPEED
      else {
        // Check if RB was released
        if (!joystick_state.fBt_RB && cOld_Bt_RB == 1) {
          fMaxSpeed += SPEED_INCREMENT;
        }
        // Check if LB was released
        if (!joystick_state.fBt_LB && cOld_Bt_LB == 1) {
          fMaxSpeed -= SPEED_INCREMENT;
        }
        // Guarantee that the speed do not exceeds the maximum and minimum
        if (fMaxSpeed > MAXIMUM_SPEED) fMaxSpeed = MAXIMUM_SPEED;
        if (fMaxSpeed < MINIMUM_SPEED) fMaxSpeed = MINIMUM_SPEED;
      }
      // Store the old status of RB and LB to verify if the button was released
      // in next iteration
      cOld_Bt_RB = joystick_state.fBt_RB;
      cOld_Bt_LB = joystick_state.fBt_LB;

      // CALCULATE EACH WHEEL SPEED

      // Get the position (modulus) of y axis of the right joystick (between -1
      // to 1)
      fAbsAnalog_R_Y = fabs(joystick_state.fAnalog_R_Y);
      // If the y position is outside the deadzone calculate the longitudinal
      // speed
      if (fAbsAnalog_R_Y > DEAD_ZONE_JOYSTICK) {
        fAbsAnalog_R_Y =
            (fAbsAnalog_R_Y - DEAD_ZONE_JOYSTICK) / (1 - DEAD_ZONE_JOYSTICK);
        if (joystick_state.fAnalog_R_Y > 0)
          fLongitudinalSpeed = fMaxSpeed * fAbsAnalog_R_Y;
        else
          fLongitudinalSpeed = fMaxSpeed * -fAbsAnalog_R_Y;
      }
      // If the y position is inside the deadzone the longitudinal speed is zero
      else {
        fLongitudinalSpeed = 0;
      }

      // Get the position (modulus) of x axis of the right joystick (between -1
      // to 1)
      fAbsAnalog_R_X = fabs(joystick_state.fAnalog_R_X);
      // If the x position is outside the deadzone calculate the lateral speed
      if (fAbsAnalog_R_X > DEAD_ZONE_JOYSTICK) {
        fAbsAnalog_R_X =
            (fAbsAnalog_R_X - DEAD_ZONE_JOYSTICK) / (1 - DEAD_ZONE_JOYSTICK);
        // Calculate the lateral speed as function of the x axis of the joystick
        // and longitudinal speed If the longitudinal speed is zero, the lateral
        // speed can reach the fMaxSpeed If the longitudinal speed is maximum
        // (1), the lateral speed is 0% of fMaxSpeed If the longitudinal speed
        // is between zero and maximum, the lateral speed is linearly
        // interpolated
        fLateral_Speed =
            1 * fAbsAnalog_R_X * fMaxSpeed *
            (1 - 0.8 * fAbsAnalog_R_Y);  // * (1 - 1.1 * fAbsAnalog_R_Y);
        // Corrects the signal of the lateral speed
        if (joystick_state.fAnalog_R_X < 0) fLateral_Speed = -fLateral_Speed;
      }
      // If the x position is inside the deadzone the lateral speed is zero
      else {
        fLateral_Speed = 0;
      }

      // If LT is pressed the speed is zero for both wheels
      if (joystick_state.fBt_LT) {
        fLeftSpeed = 0;
        fRightSpeed = 0;
      } else {
        // if(fLongitudinalSpeed >= 0)
        //{
        fLeftSpeed =
            fLateral_Speed +
            fLongitudinalSpeed;  //(1+0.6*fAbsAnalog_R_X)*fLongitudinalSpeed;
        fRightSpeed =
            -fLateral_Speed +
            fLongitudinalSpeed;  //(1+0.6*fAbsAnalog_R_X)*fLongitudinalSpeed;
                                 /*}
                                 // If the robot os going backwards, the lateral speed reverses
                                 else
                                 {
                                         fLeftSpeed = -fLateral_Speed + fLongitudinalSpeed;
                                         fRightSpeed = fLateral_Speed + fLongitudinalSpeed;
                                 }*/
      }

      // Correct radius difference
      fLeftSpeed *= RIGHT_LEFT_WHEEL_PROPORTION;

      if (joystick_state.fBt_Y && joystick_state.fBt_B) {
        fLeftSpeed = (fMaxSpeed / DEFAULT_SPEED);
        fRightSpeed = 0;
      } else if (joystick_state.fBt_Y && joystick_state.fBt_X) {
        fLeftSpeed = 0;
        fRightSpeed = (fMaxSpeed / DEFAULT_SPEED);
      } else if (joystick_state.fBt_A && joystick_state.fBt_B) {
        fLeftSpeed = 0;
        fRightSpeed = -(fMaxSpeed / DEFAULT_SPEED);
      } else if (joystick_state.fBt_A && joystick_state.fBt_X) {
        fLeftSpeed = -(fMaxSpeed / DEFAULT_SPEED);
        fRightSpeed = 0;
      } else if (joystick_state.fBt_Y) {
        fLeftSpeed = (fMaxSpeed / DEFAULT_SPEED);
        fRightSpeed = (fMaxSpeed / DEFAULT_SPEED);
      } else if (joystick_state.fBt_A) {
        fLeftSpeed = -(fMaxSpeed / DEFAULT_SPEED);
        fRightSpeed = -(fMaxSpeed / DEFAULT_SPEED);
      } else if (joystick_state.fBt_B) {
        fLeftSpeed = (fMaxSpeed / DEFAULT_SPEED / 2);
        fRightSpeed = -(fMaxSpeed / DEFAULT_SPEED / 2);
      } else if (joystick_state.fBt_X) {
        fLeftSpeed = -(fMaxSpeed / DEFAULT_SPEED / 2);
        fRightSpeed = (fMaxSpeed / DEFAULT_SPEED / 2);
      }

      /*else if(joystick_state.fBt_UP && joystick_state.fBt_RIGHT)
      {
              fLeftSpeed = (fMaxSpeed/DEFAULT_SPEED);
              fRightSpeed = 0;
      }
      else if(joystick_state.fBt_UP && joystick_state.fBt_LEFT)
      {
              fLeftSpeed = 0;
              fRightSpeed = (fMaxSpeed/DEFAULT_SPEED);
      }
      else if(joystick_state.fBt_DOWN && joystick_state.fBt_RIGHT)
      {
              fLeftSpeed = 0;
              fRightSpeed = -(fMaxSpeed/DEFAULT_SPEED);
      }
      else if(joystick_state.fBt_DOWN && joystick_state.fBt_LEFT)
      {
              fLeftSpeed = -(fMaxSpeed/DEFAULT_SPEED);
              fRightSpeed = 0;
      }
      else if(joystick_state.fBt_UP)
      {
              fLeftSpeed = (fMaxSpeed/DEFAULT_SPEED);
              fRightSpeed = (fMaxSpeed/DEFAULT_SPEED);
      }
      else if(joystick_state.fBt_DOWN)
      {
              fLeftSpeed = -(fMaxSpeed/DEFAULT_SPEED);
              fRightSpeed = -(fMaxSpeed/DEFAULT_SPEED);
      }
      else if(joystick_state.fBt_RIGHT)
      {
              fLeftSpeed = (fMaxSpeed/DEFAULT_SPEED/2);
              fRightSpeed = -(fMaxSpeed/DEFAULT_SPEED/2);
      }
      else if(joystick_state.fBt_LEFT)
      {
              fLeftSpeed = -(fMaxSpeed/DEFAULT_SPEED/2);
              fRightSpeed = (fMaxSpeed/DEFAULT_SPEED/2);
      }*/

      local_cmd.read = NOT_READ;
      local_cmd.leftWheel = fLeftSpeed;
      local_cmd.rightWheel = fRightSpeed;
      osThreadFlagsSet(SystemControllerTaskHandle,
                       SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);
    }

    // TODO: implement state change
    // buttons_mode = FREE, LOCAL, ROS or CALIBATING

    // Send a ThreadFlag to System controller to signal that the mode has
    // changed
    // osThreadFlagsSet(SystemControllerTaskHandle,
    // SYSTEM_CONTROLLER_FLAG_BUTTONS_MODE);
    if (threadFlags == IHM_EVENT) {
      HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, 1);
      ucNewCommand = 0;

      if (!strcmp((const char *)ucIHMReceiveBuff,
                  (const char *)"FT1"))  //"N_ON_"))
      {
        local_cmd.read = NOT_READ;
        local_cmd.leftWheel = 1;
        local_cmd.rightWheel = 1;
        osThreadFlagsSet(SystemControllerTaskHandle,
                         SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

      } else if (!strcmp((const char *)ucIHMReceiveBuff,
                         (const char *)"FT0"))  //"N_OFF"))
      {
        local_cmd.read = NOT_READ;
        local_cmd.leftWheel = 0;
        local_cmd.rightWheel = 0;
        osThreadFlagsSet(SystemControllerTaskHandle,
                         SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);
      } else if (!strcmp((const char *)ucIHMReceiveBuff,
                         (const char *)"BA1"))  //"S_ON_"))
      {
        local_cmd.read = NOT_READ;
        local_cmd.leftWheel = -1;
        local_cmd.rightWheel = -1;
        osThreadFlagsSet(SystemControllerTaskHandle,
                         SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

      } else if (!strcmp((const char *)ucIHMReceiveBuff,
                         (const char *)"BA0"))  //"S_OFF"))
      {
        local_cmd.read = NOT_READ;
        local_cmd.leftWheel = 0;
        local_cmd.rightWheel = 0;
        osThreadFlagsSet(SystemControllerTaskHandle,
                         SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);
      } else if (!strcmp((const char *)ucIHMReceiveBuff,
                         (const char *)"LE1"))  //"W_ON_"))
      {
        local_cmd.read = NOT_READ;
        local_cmd.leftWheel = -0.5;
        local_cmd.rightWheel = 0.5;
        osThreadFlagsSet(SystemControllerTaskHandle,
                         SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

      } else if (!strcmp((const char *)ucIHMReceiveBuff,
                         (const char *)"LE0"))  //"W_OFF"))
      {
        local_cmd.read = NOT_READ;
        local_cmd.leftWheel = 0;
        local_cmd.rightWheel = 0;
        osThreadFlagsSet(SystemControllerTaskHandle,
                         SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);
      } else if (!strcmp((const char *)ucIHMReceiveBuff,
                         (const char *)"RI1"))  //"E_ON_"))
      {
        local_cmd.read = NOT_READ;
        local_cmd.leftWheel = 0.5;
        local_cmd.rightWheel = -0.5;
        osThreadFlagsSet(SystemControllerTaskHandle,
                         SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

      } else if (!strcmp((const char *)ucIHMReceiveBuff,
                         (const char *)"RI0"))  //"E_OFF"))
      {
        local_cmd.read = NOT_READ;
        local_cmd.leftWheel = 0;
        local_cmd.rightWheel = 0;
        osThreadFlagsSet(SystemControllerTaskHandle,
                         SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);
      } else if (!strcmp((const char *)ucIHMReceiveBuff,
                         (const char *)"FL1"))  //"NWON_"))
      {
        local_cmd.read = NOT_READ;
        local_cmd.leftWheel = 0;
        local_cmd.rightWheel = 1;
        osThreadFlagsSet(SystemControllerTaskHandle,
                         SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

      } else if (!strcmp((const char *)ucIHMReceiveBuff,
                         (const char *)"FL0"))  //"NWOFF"))
      {
        local_cmd.read = NOT_READ;
        local_cmd.leftWheel = 0;
        local_cmd.rightWheel = 0;
        osThreadFlagsSet(SystemControllerTaskHandle,
                         SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);
      } else if (!strcmp((const char *)ucIHMReceiveBuff,
                         (const char *)"BL1"))  //"SWON_"))
      {
        local_cmd.read = NOT_READ;
        local_cmd.leftWheel = 0;
        local_cmd.rightWheel = -1;
        osThreadFlagsSet(SystemControllerTaskHandle,
                         SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

      } else if (!strcmp((const char *)ucIHMReceiveBuff,
                         (const char *)"BL0"))  //"SWOFF"))
      {
        local_cmd.read = NOT_READ;
        local_cmd.leftWheel = 0;
        local_cmd.rightWheel = 0;
        osThreadFlagsSet(SystemControllerTaskHandle,
                         SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);
      } else if (!strcmp((const char *)ucIHMReceiveBuff,
                         (const char *)"FR1"))  //"NEON_"))
      {
        local_cmd.read = NOT_READ;
        local_cmd.leftWheel = 1;
        local_cmd.rightWheel = 0;
        osThreadFlagsSet(SystemControllerTaskHandle,
                         SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

      } else if (!strcmp((const char *)ucIHMReceiveBuff,
                         (const char *)"FR0"))  //"NEOFF"))
      {
        local_cmd.read = NOT_READ;
        local_cmd.leftWheel = 0;
        local_cmd.rightWheel = 0;
        osThreadFlagsSet(SystemControllerTaskHandle,
                         SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);
      } else if (!strcmp((const char *)ucIHMReceiveBuff,
                         (const char *)"BR1"))  //"SEON_"))
      {
        local_cmd.read = NOT_READ;
        local_cmd.leftWheel = -1;
        local_cmd.rightWheel = 0;
        osThreadFlagsSet(SystemControllerTaskHandle,
                         SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);
      } else if (!strcmp((const char *)ucIHMReceiveBuff,
                         (const char *)"BR0"))  //"SEOFF"))
      {
        local_cmd.read = NOT_READ;
        local_cmd.leftWheel = 0;
        local_cmd.rightWheel = 0;
        osThreadFlagsSet(SystemControllerTaskHandle,
                         SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);
      } else if (!strcmp((const char *)ucIHMReceiveBuff, (const char *)"STO")) {
        local_cmd.read = NOT_READ;
        local_cmd.leftWheel = 0;
        local_cmd.rightWheel = 0;
        osThreadFlagsSet(SystemControllerTaskHandle,
                         SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);
      } else if (!strcmp((const char *)ucIHMReceiveBuff, (const char *)"AUT")) {
        cMode = ROS;
        // Send a ThreadFlag to System controller to signal that the mode has
        // changed
        osThreadFlagsSet(SystemControllerTaskHandle,
                         SYSTEM_CONTROLLER_FLAG_MODE);
      } else if (!strcmp((const char *)ucIHMReceiveBuff, (const char *)"MAN")) {
        cMode = LOCAL;
        // Send a ThreadFlag to System controller to signal that the mode has
        // changed
        osThreadFlagsSet(SystemControllerTaskHandle,
                         SYSTEM_CONTROLLER_FLAG_MODE);
      } else if (!strcmp((const char *)ucIHMReceiveBuff, (const char *)"LIV")) {
        cMode = FREE;
        // Send a ThreadFlag to System controller to signal that the mode has
        // changed
        osThreadFlagsSet(SystemControllerTaskHandle,
                         SYSTEM_CONTROLLER_FLAG_MODE);
      } else if (!strcmp((const char *)ucIHMReceiveBuff, (const char *)"TRA")) {
        cMode = LOCKED;
        // Send a ThreadFlag to System controller to signal that the mode has
        // changed
        osThreadFlagsSet(SystemControllerTaskHandle,
                         SYSTEM_CONTROLLER_FLAG_MODE);
      } else if (!strcmp((const char *)ucIHMReceiveBuff,
                         (const char *)"SE1"))  // Emergency/secure on
      {
        EMERGENCY_ENABLE = 1;
        // Send a ThreadFlag to System controller to signal that the mode has
        // changed
        osThreadFlagsSet(LcdAndLedControllerTaskHandle,
                         SYSTEM_CONTROLLER_FLAG_MODE);
      } else if (!strcmp((const char *)ucIHMReceiveBuff,
                         (const char *)"SE0"))  // Emergency/secure off
      {
        EMERGENCY_ENABLE = 0;
        // Send a ThreadFlag to System controller to signal that the mode has
        // changed
        osThreadFlagsSet(LcdAndLedControllerTaskHandle,
                         SYSTEM_CONTROLLER_FLAG_MODE);
      }
    }

    // Polling the buttons state
    if (HAL_GPIO_ReadPin(BT1_GPIO_Port, BT1_Pin)) {
      HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, 1);
      cMode = LOCAL;
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_MODE);
    } else if (HAL_GPIO_ReadPin(BT2_GPIO_Port, BT2_Pin)) {
      HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, 1);
      cMode = ROS;
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_MODE);
    } else if (HAL_GPIO_ReadPin(BT3_GPIO_Port, BT3_Pin)) {
      HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, 1);
      cMode = FREE;
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_MODE);
    } else if (HAL_GPIO_ReadPin(BT4_GPIO_Port, BT4_Pin)) {
      HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, 1);
      cMode = LOCKED;
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_MODE);
    }

    osDelay(MILISECONDS_TO_TICKS(20));
  }
  /* USER CODE END ButtonsController */
}
