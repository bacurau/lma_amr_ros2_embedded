#pragma once

#include "usb_driver.h"

struct usb_device_driver get_joystick_driver();

/**
 * @brief This enum represents how a controller encodes the dpad directions.
 *
 */
enum DpadDirection {
  kDPadDirection_N = 0,
  kDPadDirection_NE,
  kDPadDirection_E,
  kDPadDirection_SE,
  kDPadDirection_S,
  kDPadDirection_SW,
  kDPadDirection_W,
  kDPadDirection_NW,
  kDPadDirection_NONE,
};

/**
 * @brief This is a struct that can be used to parse the report sent from the
 *        controller, and to represent the current state of it.
 *
 */
typedef struct {
  // The first four bytes are the joystick info.
  uint8_t left_x, left_y, right_x, right_y;  // joystick

  // The 5th byte is the dpad and buttons on the right.
  struct {
    enum DpadDirection dpad : 4;
    uint8_t face_left : 1;   // west
    uint8_t face_down : 1;   // south
    uint8_t face_right : 1;  // east
    uint8_t face_up : 1;     // north
  };

  // The 6th byte is the upper, middle, and joystick buttons
  struct {
    uint8_t left_shoulder : 1;
    uint8_t right_shoulder : 1;
    uint8_t left_trigger : 1;
    uint8_t right_trigger : 1;
    uint8_t menu_secondary : 1;
    uint8_t menu_primary : 1;
    uint8_t left_stick_click : 1;
    uint8_t right_stick_click : 1;
  };
} controller_report_t;
