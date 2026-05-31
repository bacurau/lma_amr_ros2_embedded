// Private includes.
// RTOS
#include "FreeRTOS.h"
#include "cmsis_os2.h"

// stdlib
#include <assert.h>

// STM32
#include "main.h"

// Lma code
#include "joystick_driver.h"
#include "log/log.h"
#include "os_handles.h"
#include "shared_data.h"
#include "tasks_parameters.h"

const static char TAG[] = "joystick task";

// TODO I feel this conversion should happen in the usb driver.
const uint8_t kJoystickMiddlePointFloor = (UINT8_MAX / 2);
const uint8_t kJoystickMiddlePointCeiling = (UINT8_MAX / 2) + 1;

static void joystick_task_handle_message(kJoystickDriverQueueMessageType *joystick_info);

/**
 * @brief Function implementing the Joystick thread.
 * @param argument: Not used
 * @retval None
 */
void joystick_task(void *argument) {
  static kJoystickDriverQueueMessageType joystick_info = {0};

  for (;;) {
    // TODO Should we handle disconnection and connection as well? This will
    // allow this thread to sleep.

    osStatus_t mailbox_result =
        osMessageQueueGet(g_joystick_driver_queue_handle, &joystick_info, NULL, kJoystickTaskMaxPeriodTicks);

    switch (mailbox_result) {
      case osOK:
        joystick_task_handle_message(&joystick_info);
        break;

      case osErrorTimeout:
        // This isn't unexpected, so no specific handling is required.
        LOG_VERBOSE(TAG, "No command received, timing out.", 0);
        break;
      default:
        // This is a bug, the code should only reach the main body if the mailbox
        // was initialized, and this is run in normal code, not in a ISR.

        // All expected cases for this function have been handled explicitly,
        // it should not reach here.
        LOG_ERROR(TAG, "Bug found in line: %d, asserting", __LINE__);
        assert(false);
        break;
    }
  }
}

static void joystick_task_handle_message(kJoystickDriverQueueMessageType *joystick_info) {
  // TODO This will be reworked in another change, but this needs better
  // syncronization, maybe using the mailbox.

  // We only use the left analog stick.
  // Map its reading to a float

  // This mapping has a small inconsistency: The middle point is 127.5, which
  // is not representable in an integer, so we subtract from the floor of the
  // middle point from the value, and multiply by the inverse of the ceiling of
  // the middle point. This will add a small bias (1/128) towards infinity,
  // which means that the mapping will be: [0,255] -> [−0.9921875, 1]. This
  // error is deemed reasonable. If eventually there is a need for a more
  // accurate mapping, the formula: value / (float_midle_point / 2.0) - 1.0 can
  // be used, but this would require more floating point operations.
  joystick_state.fAnalog_R_X =
      ((int16_t)joystick_info->right_x - kJoystickMiddlePointFloor) * (1.0f / (kJoystickMiddlePointCeiling));
  joystick_state.fAnalog_R_Y =
      ((int16_t)joystick_info->right_y - kJoystickMiddlePointFloor) * (-1.0f / (kJoystickMiddlePointCeiling));

  joystick_state.fBt_RB = joystick_info->right_shoulder;
  joystick_state.fBt_LB = joystick_info->left_shoulder;
  joystick_state.fBt_RT = joystick_info->right_trigger;
  joystick_state.fBt_LT = joystick_info->left_trigger;

  joystick_state.fBt_A = joystick_info->face_down;
  joystick_state.fBt_B = joystick_info->face_right;
  joystick_state.fBt_X = joystick_info->face_left;
  joystick_state.fBt_Y = joystick_info->face_up;

  joystick_state.read = NOT_READ;

  // Send a ThreadFlag to Buttons Controller to signal that the joystick
  // state has changed
  osThreadFlagsSet(ButtonsControllerTaskHandle, JOYSTICK_EVENT);
}
