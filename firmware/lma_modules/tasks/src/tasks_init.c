#include "tasks_init.h"

#include <assert.h>

#include "cmsis_os2.h"
#include "shared_data.h"

// Data for mpmc
static batteryStruct battery;
static motorsCurrentStruct motors_current;
static laserSensorsStruct laser_sensors;
static ultrasonicSensorsStruct ultrasonic_sensors;
static tempSensorsStruct temp_sensors;
static encoderStruct encoder;

void tasks_init() {
  mpmc_init(&battery_mpmc, (void *)&battery);
  mpmc_init(&motors_mpmc, (void *)&motors_current);
  mpmc_init(&laser_mpmc, (void *)&laser_sensors);
  mpmc_init(&ultrasonic_sensors_mpmc, (void *)&ultrasonic_sensors);
  mpmc_init(&temp_sensors_mpmc, (void *)&temp_sensors);
  mpmc_init(&encoder_mpmc, (void *)&encoder);

  osMessageQueueAttr_t joystick_mailbox_attr = {
      .name = "joystick_mailbox_attr"};  // The other attributes are 0 initialized in C99.

  g_joystick_driver_queue_handle =
      osMessageQueueNew(kJoystickDriverQueueNumberOfItems, sizeof(kJoystickDriverQueueMessageType), &joystick_mailbox_attr);
  assert(g_joystick_driver_queue_handle != NULL);
}