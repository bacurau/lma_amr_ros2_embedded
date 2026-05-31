#pragma once
#include "FreeRTOS.h"

#define kMaxNumberOfTasks (10)

#define ms_to_ticks(time_ms) (pdMS_TO_TICKS(time_ms))

#define kSensorsReadingTaskDelayTicks (ms_to_ticks(50))
#define kMonitorTaskDelayTicks (ms_to_ticks(10))

#define PUBLISHER_PERIOD_MS 50.0                                    // in miliseconds
#define TICKS_PUBLISHER_PERIOD_MS ms_to_ticks(PUBLISHER_PERIOD_MS)  // in ticks

#define SENSORS_TIMER_PERIOD PUBLISHER_PERIOD_MS                                       // in miliseconds
#define TICKS_SENSORS_TIMER_PERIOD (SENSORS_TIMER_PERIOD / 1000 * configTICK_RATE_HZ)  // in ticks

#define SYSTEM_CONTROLLER_TIMEOUT_MS (10 * PUBLISHER_PERIOD_MS)
#define TICKS_SYSTEM_CONTROLLER_TIMEOUT ms_to_ticks(SYSTEM_CONTROLLER_TIMEOUT_MS)

#define MOTORS_COMMAND_TIMEOUT_MS (2.5 * SYSTEM_CONTROLLER_TIMEOUT_MS)
#define kMotorControllerTaskDelayTicks ms_to_ticks(MOTORS_COMMAND_TIMEOUT_MS)



#define JETSON_CONNECTION_TIMEOUT 0.5  // in sec
#define JETSON_CONNECTION_TIMEOUT_COUNTS (JETSON_CONNECTION_TIMEOUT * 1000 / PUBLISHER_PERIOD_MS)

#define MOTOR_MUSIC_HISTERESYS_TIEMOUT_S 10
#define MOTOR_MUSIC_HISTERESYS_TIEMOUT (MOTOR_MUSIC_HISTERESYS_TIEMOUT_S / (PUBLISHER_PERIOD_MS / 1000.0))


#define kJoystickTaskMaxPeriodTicks osWaitForever
