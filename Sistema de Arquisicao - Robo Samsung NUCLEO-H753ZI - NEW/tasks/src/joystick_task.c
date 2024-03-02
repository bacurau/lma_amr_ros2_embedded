// Private includes.
// RTOS
#include "FreeRTOS.h"
#include "cmsis_os2.h"

// stdlib
#include <stdio.h>

// STM32
#include "main.h"
#include "usb_host.h"
#include "usbh_def.h"
#include "usbh_hid.h"

// Own code
#include "os_handles.h"
#include "shared_data.h"

// External variables used by the USB Host
extern HID_JOY_Info_TypeDef joy_info;
extern USBH_HandleTypeDef hUsbHostFS;

/* USER CODE BEGIN Header_StartJoystick */
/**
 * @brief Function implementing the Joystick thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartJoystick */
void joystick_task(void *argument) {
  /* USER CODE BEGIN StartJoystick */

  /* init code for USB_HOST */
  MX_USB_HOST_Init();

  /*Power up the USB */
  HAL_GPIO_WritePin(USB_JOYSTICK_EN_GPIO_Port, USB_JOYSTICK_EN_Pin, 1);

  /* Infinite loop */
  for (;;) {

    if (USBH_HID_GetDeviceType(&hUsbHostFS) == HID_JOYSTICK) {
      // se chegou um novo dado
      if (USBH_HID_GetJoyInfo(&hUsbHostFS) != NULL) {
        // Configure the analog readings between -1 and 1
        joystick_state.fAnalog_R_X = (joy_info.R_X - JOY_R_X_INIT) * 0.0078125;
        joystick_state.fAnalog_R_Y = (joy_info.R_Y - JOY_R_Y_INIT) * -0.0078125;

        joystick_state.fBt_RB = (joy_info.Buttons_2 & BUTTONS2_RB) ? 1 : 0;
        joystick_state.fBt_LB = (joy_info.Buttons_2 & BUTTONS2_LB) ? 1 : 0;
        joystick_state.fBt_RT = (joy_info.Buttons_2 & BUTTONS2_RT) ? 1 : 0;
        joystick_state.fBt_LT = (joy_info.Buttons_2 & BUTTONS2_LT) ? 1 : 0;

        joystick_state.fBt_A = (joy_info.Buttons_1 & BUTTONS1_A) ? 1 : 0;
        joystick_state.fBt_B = (joy_info.Buttons_1 & BUTTONS1_B) ? 1 : 0;
        joystick_state.fBt_X = (joy_info.Buttons_1 & BUTTONS1_X) ? 1 : 0;
        joystick_state.fBt_Y = (joy_info.Buttons_1 & BUTTONS1_Y) ? 1 : 0;

        /*joystick_state.fBt_UP = (joy_info.Buttons_1 & BUTTONS1_UP) ? 1 : 0;
        joystick_state.fBt_DOWN = (joy_info.Buttons_1 & BUTTONS1_DOWN) ? 1 : 0;
        joystick_state.fBt_LEFT = (joy_info.Buttons_1 & BUTTONS1_LEFT) ? 1 : 0;
        joystick_state.fBt_RIGHT = (joy_info.Buttons_1 & BUTTONS1_RIGHT) ? 1 :
        0;*/

        joystick_state.read = NOT_READ;

        // Send a ThreadFlag to Buttons Controller to signal that the joystick
        // state has changed
        osThreadFlagsSet(ButtonsControllerTaskHandle, JOYSTICK_EVENT);
      }
    } else {
      // reset the USB once
      HAL_GPIO_WritePin(USB_OTG_FS_PWR_EN_GPIO_Port, USB_OTG_FS_PWR_EN_Pin, 0);
      // HAL_UART_Receive_IT(&huart5, &ucRXBuff, 1);
      osDelay(MILISECONDS_TO_TICKS(200));
      HAL_GPIO_WritePin(USB_OTG_FS_PWR_EN_GPIO_Port, USB_OTG_FS_PWR_EN_Pin, 1);
      // HAL_UART_Receive_IT(&huart5, &ucRXBuff, 0);
      osDelay(MILISECONDS_TO_TICKS(200));
      HAL_GPIO_WritePin(USB_OTG_FS_PWR_EN_GPIO_Port, USB_OTG_FS_PWR_EN_Pin, 0);
      // HAL_UART_Receive_IT(&huart5, &ucRXBuff, 1);
      osDelay(MILISECONDS_TO_TICKS(3000));
    }

    osDelay(5);
  }
  /* USER CODE END StartJoystick */
}
