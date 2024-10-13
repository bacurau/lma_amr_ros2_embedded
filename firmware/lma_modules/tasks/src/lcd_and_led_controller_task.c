// Private includes.
// RTOS
#include "FreeRTOS.h"
#include "cmsis_os2.h"

// stdlib
#include <stdio.h>

// STM32
#include "main.h"
#include "usart.h"

// Own code
#include "os_flags.h"
#include "shared_data.h"

/* USER CODE BEGIN Header_LcdAndLedController */
/**
 * @brief Function implementing the LcdAndLedControllerTask thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_LcdAndLedController */
void lcd_and_led_controller_task(void *argument) {
  /* USER CODE BEGIN LcdAndLedController */
  // unsigned char ucLCD0Msg[21], ucLCD1Msg[21], ucLCD2Msg[21], ucLCD3Msg[21];
  // uint32_t threadFlags;

  char lastMode = LOCAL;

  // Wait for wakeUpEventFlag set by InitializeSystem task
  osEventFlagsWait(wakeUpEventFlagHandle, WAKE_UP_EVENT_FLAG, osFlagsNoClear,
                   osWaitForever);

  // Initialize the LCD
  // lcdInit(&hi2c3, (uint8_t)0x27, (uint8_t)4, (uint8_t)20);

  /* Infinite loop */
  for (;;) {
    unsigned char ucTemp[32];

    // controls the display update period (TICKS_LCD_LED_CONTROLLER_WAIT_PERIOD)
    osThreadFlagsWait(LCD_LED_CONTROLLER_FLAG_EVENT, osFlagsWaitAny,
                      TICKS_LCD_LED_CONTROLLER_WAIT_PERIOD);

    if (cInitBat) {
      // Update battery charge on the IHM
      sprintf((char *)ucTemp, "j0.val=%d   ",
              (unsigned int)(battery_sctruct.dPercentage + 0.5));
      unsigned char ucLen = strlen((char *)ucTemp);
      ucTemp[ucLen - 3] = 0xFF;
      ucTemp[ucLen - 2] = 0xFF;
      ucTemp[ucLen - 1] = 0xFF;
      HAL_UART_Transmit(&huart5, ucTemp, ucLen, 100);
    }

    // If the system is in ROS mode, turn on the red LED and Jetson Aux2
    if (system_mode_status.mode == ROS && lastMode != ROS) {
      HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, 1);
      HAL_GPIO_WritePin(IN_OUT_JETSON_ARM2_GPIO_Port, IN_OUT_JETSON_ARM2_Pin,
                        1);

      // Update the Mode on the IHM
      /*sprintf((char *)ucTemp, "j0.val=XX   ");
      unsigned char ucLen = strlen((char*)ucTemp);
      ucTemp[ucLen-3] = 0xFF;
      ucTemp[ucLen-2] = 0xFF;
      ucTemp[ucLen-1] = 0xFF;
      HAL_UART_Transmit_IT(&huart5, ucTemp, ucLen);*/

      sprintf((char *)ucTemp, "va2.txt=\"AUT\"   ");
      unsigned char ucLen = strlen((char *)ucTemp);
      ucTemp[ucLen - 3] = 0xFF;
      ucTemp[ucLen - 2] = 0xFF;
      ucTemp[ucLen - 1] = 0xFF;
      HAL_UART_Transmit(&huart5, ucTemp, ucLen, 100);

      lastMode = ROS;
    } else if (system_mode_status.mode != ROS && lastMode == ROS) {
      HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, 0);
      HAL_GPIO_WritePin(IN_OUT_JETSON_ARM2_GPIO_Port, IN_OUT_JETSON_ARM2_Pin,
                        0);

      // Update the Mode on the IHM
      /* sprintf((char *)ucTemp, "j0.val=XX   ");
unsigned char ucLen = strlen((char*)ucTemp);
ucTemp[ucLen-3] = 0xFF;
ucTemp[ucLen-2] = 0xFF;
ucTemp[ucLen-1] = 0xFF;
HAL_UART_Transmit_IT(&huart5, ucTemp, ucLen);*/

      sprintf((char *)ucTemp, "va2.txt=\"MAN\"   ");
      unsigned char ucLen = strlen((char *)ucTemp);
      ucTemp[ucLen - 3] = 0xFF;
      ucTemp[ucLen - 2] = 0xFF;
      ucTemp[ucLen - 1] = 0xFF;
      HAL_UART_Transmit(&huart5, ucTemp, ucLen, 100);

      lastMode = LOCAL;
    }

    // If the system is in EMERGENCY, turn on the red LED and Jetson Aux1
    if (system_mode_status.emergency_status == EMERGENCY)
      HAL_GPIO_WritePin(IN_OUT_JETSON_ARM1_GPIO_Port, IN_OUT_JETSON_ARM1_Pin,
                        1);
    else
      HAL_GPIO_WritePin(IN_OUT_JETSON_ARM1_GPIO_Port, IN_OUT_JETSON_ARM1_Pin,
                        0);

    osDelay(200);

    /*osMutexAcquire(LCDDataMutexHandle, osWaitForever);
// TODO: Send message to the display and update the status LEDs and the buzzer
//Read and write:
//LCD_LED_buzzer_data.leds[0] //red
//LCD_LED_buzzer_data.leds[1] //yellow
//LCD_LED_buzzer_data.leds[2] //green
//LCD_LED_buzzer_data.buzzer
//LCD_LED_buzzer_data.msgDisplayLine1
//LCD_LED_buzzer_data.msgDisplayLine2
//LCD_LED_buzzer_data.msgDisplayLine3
//LCD_LED_buzzer_data.msgDisplayLine4

     sprintf((char *)ucLCD0Msg, "Scooby Scobydooo !!!");
     if(system_mode_status.mode == CONFIGURING)
             sprintf((char *)ucLCD1Msg, "Mode: CONFIGURING");
     else if(system_mode_status.mode == LOCAL)
             sprintf((char *)ucLCD1Msg, "Mode: LOCAL");
     else if(system_mode_status.mode == ROS)
             sprintf((char *)ucLCD1Msg, "Mode: ROS");
     else if(system_mode_status.mode == FREE)
             sprintf((char *)ucLCD1Msg, "Mode: FREE");

     if(system_mode_status.emergency_status == SAFE)
             sprintf((char *)ucLCD2Msg, "Status: SAFE");
     else if(system_mode_status.emergency_status == PRE_EMERGENCY)
             sprintf((char *)ucLCD2Msg, "Status:PRE:%d",
(system_mode_status.emergency_cause & PRE_EMERGENCY_MASK)); else
if(system_mode_status.emergency_status == EMERGENCY) sprintf((char *)ucLCD2Msg,
"Status:EME:%d", (system_mode_status.emergency_cause & EMERGENCY_MASK));

     sprintf((char *)ucLCD3Msg, "Battery: %3d %%", (unsigned
int)battery_sctruct.dPercentage);

      // Set cursor at zero position of line 0
      lcdSetCursorPosition(0, 0);
      // Print text at cursor position
      lcdPrintStr((uint8_t*)ucLCD0Msg, strlen((char *)ucLCD0Msg));

      // Set cursor at zero position of line 1
      lcdSetCursorPosition(0, 1);
      // Print text at cursor position
      // Check if the display is with communication error
      lcdPrintStr((uint8_t*)ucLCD1Msg, strlen((char *)ucLCD1Msg));

      // Set cursor at zero position of line 2
      lcdSetCursorPosition(0, 2);
      // Print text at cursor position
      // Check if the display is with communication error
      lcdPrintStr((uint8_t*)ucLCD2Msg, strlen((char *)ucLCD2Msg));

      // Set cursor at zero position of line 3
      lcdSetCursorPosition(0, 3);
      // Print text at cursor position
      // Check if the display is with communication error
      lcdPrintStr((uint8_t*)ucLCD3Msg, strlen((char *)ucLCD3Msg));
osMutexRelease(LCDDataMutexHandle);

osDelay(500);*/
  }
  /* USER CODE END LcdAndLedController */
}
