#include "joystick_driver.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "log/log.h"
#include "queue_overwrite.h"
#include "shared_data.h"
#include "usb_driver.h"

#if (CURRENT_LOG_LEVEL >= LOG_LEVEL_VERBOSE)
#include <stdio.h>
#endif  // (CURRENT_LOG_LEVEL >= LOG_LEVEL_VERBOSE)

static const char* TAG = "joystick_driver";

// Private functions prototypes:
#if (CURRENT_LOG_LEVEL >= LOG_LEVEL_VERBOSE)
static void log_controller_input(const controller_report_t* joystick_report);
#endif  //  CURRENT_LOG_LEVEL>=LOG_LEVEL_VERBOSE

// The first four bits of the byte are the dpad
static const uint8_t kDpadMask = 0x0F;
static const uint8_t kDpadShift = 0;

// The 5th bit is the left button (commonly X on Xbox, square in PlayStation)
static const uint8_t kFaceLeftMask = 0x10;
static const uint8_t kFaceLeftShift = 4;

// The 6th bit is the down button (commonly A on Xbox, cross in PlayStation)
static const uint8_t kFaceDownMask = 0x20;
static const uint8_t kFaceDownShift = 5;

// The 7th bit is the Right button (commonly B on Xbox, circle in PlayStation)
static const uint8_t kFaceRightMask = 0x40;
static const uint8_t kFaceRightShift = 6;

// The 8th bit is the up button (commonly Y on Xbox, triangle in PlayStation)
static const uint8_t kFaceUpMask = 0x80;
static const uint8_t kFaceUpShift = 7;
//
//

// The 1st bit is the left shoulder (LB on Xbox, L1 on PlayStation)
static const uint8_t kLeftShoulderMask = 0x01;
static const uint8_t kLeftShoulderShift = 0;

// The 2nd bit is the right shoulder (RB on Xbox, R1 on PlayStation)
static const uint8_t kRightShoulderMask = 0x02;
static const uint8_t kRightShoulderShift = 1;

// The 3rd bit is the left trigger (LT on Xbox, L2 on PlayStation)
static const uint8_t kLeftTriggerMask = 0x04;
static const uint8_t kLeftTriggerShift = 2;

// The 4th bit is the right trigger (RT on Xbox, R2 on PlayStation)
static const uint8_t kRightTriggerMask = 0x08;
static const uint8_t kRightTriggerShift = 3;

// The 5th bit is the secondary (left) menu (Back on Xbox, Select on PlayStation)
static const uint8_t kMenuSecondaryMask = 0x10;
static const uint8_t kMenuSecondaryShift = 4;

// The 6th bit is the primary (right) menu (Start on Xbox, Start on PlayStation)
static const uint8_t kMenuPrimaryMask = 0x20;
static const uint8_t kMenuPrimaryShift = 5;

// The 7th bit is the left stick click (L3 on PlayStation)
static const uint8_t kLeftStickClickMask = 0x40;
static const uint8_t kLeftStickClickShift = 6;

// The 8th bit is the right stick click (R3 on PlayStation)
static const uint8_t kRightStickClickMask = 0x80;
static const uint8_t kRightStickClickShift = 7;

// Check if device is the Logitech F710 controller
static inline bool is_valid_controller(uint16_t vid, uint16_t pid) {
  // Our controller, the Logitech f710 has two modes:
  // 1. When only the dongle is plugged and the controller is sleeping, or when
  //    he is in mode X, then VID = 046D, PID = C22F
  // 2. When the controller is in mode D, then VID = 046D, PID = C219

  // This driver only support the D mode, aka directInput the standard USB
  // controller protocol. X is from Xinput and is proprietary from Microsoft.

  const uint16_t kLogitechVID = 0X046D;
  const uint16_t kLogitechDModePID = 0XC219;
  const uint16_t kLogitechXModePID = 0XC22F;

  if (vid == kLogitechVID && pid == kLogitechXModePID) {
    LOG_WARNING(TAG, "Controller is set to X mode, this driver does not support it.", 0);
  }

  return (vid == kLogitechVID && pid == kLogitechDModePID);
}

static void joystick_mount(uint8_t dev_addr, uint8_t instance, uint8_t const* desc_report, uint16_t desc_len,
                           uint16_t vid, uint16_t pid) {
  LOG_INFO(TAG, "joystick mounted", 0);
}

#define kJoystickReportLen (8U)
static void joystick_received_report(uint8_t dev_addr, uint8_t instance, uint8_t const* report, uint16_t len,
                                     uint16_t vid, uint16_t pid) {
  if (len != kJoystickReportLen) {
    LOG_WARNING(TAG, "Unexpected report length, don't know how to parse it.", 0);
    return;
  }

  uint8_t buffer[kJoystickReportLen];
  controller_report_t joystick_report;
  controller_report_t joystick_report_scratch;
  memcpy(&buffer, report, kJoystickReportLen);

  // Parsing the report id
  uint8_t const report_id = report[0];

  // all buttons state is stored in ID 1
  if (report_id != 1) {
    LOG_WARNING(TAG, "Unexpected report id, don't know how to parse it.", 0);
    return;
  }

  // Parse the report into what buttons where pressed.

  // The first four bytes are the joystick info.
  joystick_report.left_x = buffer[1];
  joystick_report.left_y = buffer[2];
  joystick_report.right_x = buffer[3];
  joystick_report.right_y = buffer[4];

  joystick_report.dpad = (buffer[5] & kDpadMask) >> kDpadShift;
  joystick_report.face_left = (buffer[5] & kFaceLeftMask) >> kFaceLeftShift;
  joystick_report.face_down = (buffer[5] & kFaceDownMask) >> kFaceDownShift;
  joystick_report.face_right = (buffer[5] & kFaceRightMask) >> kFaceRightShift;
  joystick_report.face_up = (buffer[5] & kFaceUpMask) >> kFaceUpShift;

  joystick_report.left_shoulder = (buffer[6] & kLeftShoulderMask) >> kLeftShoulderShift;
  joystick_report.right_shoulder = (buffer[6] & kRightShoulderMask) >> kRightShoulderShift;
  joystick_report.left_trigger = (buffer[6] & kLeftTriggerMask) >> kLeftTriggerShift;
  joystick_report.right_trigger = (buffer[6] & kRightTriggerMask) >> kRightTriggerShift;
  joystick_report.menu_secondary = (buffer[6] & kMenuSecondaryMask) >> kMenuSecondaryShift;
  joystick_report.menu_primary = (buffer[6] & kMenuPrimaryMask) >> kMenuPrimaryShift;
  joystick_report.left_stick_click = (buffer[6] & kLeftStickClickMask) >> kLeftStickClickShift;
  joystick_report.right_stick_click = (buffer[6] & kRightStickClickMask) >> kRightStickClickShift;

  // The 8th byte is unused.

#if (CURRENT_LOG_LEVEL >= LOG_LEVEL_VERBOSE)
  log_controller_input(&joystick_report);
#endif  // (CURRENT_LOG_LEVEL >= LOG_LEVEL_VERBOSE)

  // This is hardcoded to send the data to a fixed mailbox, being hardcoded is
  // a bit dissonant with the rest of the USB driver architecture, but in the
  // end, the robot will only need one controller at a time anyway. In the
  // future, perhaps rewrite this to get the handle from a context void pointer
  // that is passed in the driver registration?
  queue_overwrite_write(g_joystick_driver_queue_handle, &joystick_report, &joystick_report_scratch, NULL);
}

// A debug block to print the state of the controller.
#if (CURRENT_LOG_LEVEL >= LOG_LEVEL_VERBOSE)
static void log_controller_input(const controller_report_t* joystick_report) {
#define kLogBufferSize 128U
  // No problem in keeping a static buffer, since there should be no
  // overlapping calls to a driver function, from how the TinyUSB stack works.
  static char log_buffer[kLogBufferSize];
  char* log_buffer_head = log_buffer;
  static int written_characters = 0;
  ssize_t remaining_buffer_entries = kLogBufferSize;

  // This is not something that I normally do, but since its only for a debug
  // function, and it abstracts most of the noise, I see no harm. snprintf is
  // very annoying to use for appending to a buffer:
#define LOCAL_PRINT(fmt, ...)                                                                     \
  do {                                                                                            \
    written_characters = snprintf(log_buffer_head, remaining_buffer_entries, fmt, ##__VA_ARGS__); \
    if (written_characters < 0 || written_characters >= remaining_buffer_entries) {               \
      goto error;                                                                                 \
    }                                                                                             \
    remaining_buffer_entries -= written_characters;                                               \
    log_buffer_head += written_characters;                                                        \
  } while (0)

  static char* dpad_name[] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW", "NONE"};

  LOCAL_PRINT("(%" PRIu32 ", %" PRIu32 ") (%" PRIu32 ", %" PRIu32 ")", (uint32_t)joystick_report->left_x,
              (uint32_t)joystick_report->left_y, (uint32_t)joystick_report->right_x,
              (uint32_t)joystick_report->right_y);
  LOCAL_PRINT(" %s", dpad_name[joystick_report->dpad]);
  if (joystick_report->face_down) LOCAL_PRINT(" face_down");
  if (joystick_report->face_left) LOCAL_PRINT(" face_left");
  if (joystick_report->face_right) LOCAL_PRINT(" face_right");
  if (joystick_report->face_up) LOCAL_PRINT(" face_up");
  if (joystick_report->menu_primary) LOCAL_PRINT(" menu_primary");
  if (joystick_report->menu_secondary) LOCAL_PRINT(" menu_secondary");
  if (joystick_report->right_shoulder) LOCAL_PRINT(" right_shoulder");
  if (joystick_report->left_shoulder) LOCAL_PRINT(" left_shoulder");
  if (joystick_report->right_trigger) LOCAL_PRINT(" right_trigger");
  if (joystick_report->left_trigger) LOCAL_PRINT(" left_trigger");
  if (joystick_report->right_stick_click) LOCAL_PRINT(" right_stick_click");
  if (joystick_report->left_stick_click) LOCAL_PRINT(" left_stick_click");

  LOG_VERBOSE(TAG, "%s", log_buffer);
  return;
error:
  snprintf(log_buffer, kLogBufferSize, "Error during formating.");
  LOG_ERROR(TAG, "%s", log_buffer);
  return;
}
#endif  // (CURRENT_LOG_LEVEL>=LOG_LEVEL_VERBOSE)

static const struct usb_device_driver joystick_driver = {
    .name = "joystick_driver",
    .check_vid_pid_func_ptr = is_valid_controller,
    .on_mount_cb_ptr = joystick_mount,
    .on_received_report_cb_ptr = joystick_received_report,
    .on_unmount_cb_ptr = NULL,
};

struct usb_device_driver get_joystick_driver() { return joystick_driver; }
