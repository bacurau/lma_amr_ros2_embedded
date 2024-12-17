// Private includes.
// RTOS
#include "FreeRTOS.h"
#include "cmsis_os2.h"

// stdlib
#include <assert.h>
#include <stdio.h>

// STM32
#include "main.h"

// Own code
#include "monitor.h"
#include "mpmc.h"
#include "os_handles.h"
#include "shared_data.h"
#include "tasks_parameters.h"

// Private variables

/* USER CODE BEGIN Header_SystemController */
/**
 * @brief Function implementing the SystemControllerTask thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_SystemController */
void SystemController(void* argument) {
  /* USER CODE BEGIN SystemController */

  // Temporary motors commands
  double motorLeftCmd, motorRightCmd;
  char cMotorCmd;

  char cEnteredInEmergency = 0;  //,cOldMode = INIT_MODE;

  // thread flags which signalizes: new ROS command, new button command, new
  // sensor data, and emergency.
  uint32_t threadFlags;

  // Init system mode and state
  system_mode_status.mode = CONFIGURING;
  system_mode_status.emergency_status = SAFE;
  system_mode_status.emergency_cause = NO_EMERGENCY;

  // Wait for wakeUpEventFlag set by InitializeSystem task
  osEventFlagsWait(wakeUpEventFlagHandle, WAKE_UP_EVENT_FLAG, osFlagsNoClear, osWaitForever);

  // After configuration, the system starts in the mode ROS
  system_mode_status.mode = INIT_MODE;

  mpmc_bitfield laser_mpmc_bitfield = 0;
  mpmc_bitfield ultrassonic_sensors_mpmc_bitfield = 0;
  osDelay(10000);  // Temporary delay to allow the sensor task to initialized the mpmc
  assert(mpmc_register_for_notification(&laser_mpmc, &laser_mpmc_bitfield) == MPMC_OK);
  assert(mpmc_register_for_notification(&ultrassonic_sensors_mpmc, &ultrassonic_sensors_mpmc_bitfield) ==
         MPMC_OK);

  monitor_id_t monitor_id = subscribe(kSensorsReadingTaskDelayTicks);

  /* Infinite loop */
  for (;;) {
    // // TODO this is for testing the monitor task:
    // if ((osKernelGetTickCount() / ms_to_ticks(1000)) % 2 == 1) {
    //   osDelay(ms_to_ticks(50));
    // }

    loop_end(monitor_id);
    // Wait for thread flags (the thread flags are defined in main.h)
    if (system_mode_status.mode == LOCAL)
      threadFlags = osThreadFlagsWait(SYSTEM_CONTROLLER_FLAG_ALL, osFlagsWaitAny, 50);
    else
      threadFlags =
          osThreadFlagsWait(SYSTEM_CONTROLLER_FLAG_ALL, osFlagsWaitAny, TICKS_SYSTEM_CONTROLLER_TIMEOUT);
    loop_start(monitor_id);

    // If a button was pressed verify if MODE changed
    if (threadFlags == SYSTEM_CONTROLLER_FLAG_MODE) {
      // Check if the mode changed
      if (cMode == ROS) {
        if (system_mode_status.emergency_status != EMERGENCY) {
          system_mode_status.mode = ROS;

          osThreadSuspend(JoystickTaskHandle);

          // Send a ThreadFlag to System controller to sinalize that a new ROS
          // command is available
          osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_ROS_CMD);

          /*ROS_cmd.read = NOT_READ;
  ROS_cmd.leftWheel = 0;
  ROS_cmd.rightWheel = 0;*/
        } else {
          system_mode_status.mode = LOCAL;

          osThreadResume(JoystickTaskHandle);

          /*local_cmd.read = NOT_READ;
  local_cmd.leftWheel = 0;
  local_cmd.rightWheel = 0;*/
        }
      } else if (cMode == LOCAL) {
        system_mode_status.mode = LOCAL;

        osThreadResume(JoystickTaskHandle);

        /*local_cmd.read = NOT_READ;
local_cmd.leftWheel = 0;
local_cmd.rightWheel = 0;*/
      } else if (cMode == FREE) {
        system_mode_status.mode = FREE;

        /*local_cmd.read = NOT_READ;
local_cmd.leftWheel = 0;
local_cmd.rightWheel = 0;*/
      } else if (cMode == LOCKED) {
        system_mode_status.mode = LOCKED;

        // local_cmd.read = NOT_READ;

      } else if (cMode == CALIBRATING) {
        system_mode_status.mode = CALIBRATING;

        // local_cmd.read = NOT_READ;
      }

      ROS_cmd.read = NOT_READ;
      ROS_cmd.leftWheel = 0;
      ROS_cmd.rightWheel = 0;

      local_cmd.read = NOT_READ;
      local_cmd.leftWheel = 0;
      local_cmd.rightWheel = 0;
    }

    // Check if it occurs a timeout
    if (threadFlags == SYSTEM_CONTROLLER_FLAG_TIMEOUT) {
      // set the emergency timeout cause
      system_mode_status.emergency_cause |= COMMUNICATION_TIMEOUT;

      // Stop the motors speed to zero if lost connection to Jetson (ROS mode)
      // or when do not receive local commands (LOCAL mode)
      ROS_cmd.read = NOT_READ;
      ROS_cmd.leftWheel = 0;
      ROS_cmd.rightWheel = 0;

      // Send a ThreadFlag to System controller to sinalize that a new ROS
      // command is available
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_ROS_CMD);
    } else {
      // clean the emergency timeout cause
      system_mode_status.emergency_cause &= ~COMMUNICATION_TIMEOUT;
    }

    // Check if the system is entering or exiting the state of EMERGENCY
    if (threadFlags == SYSTEM_CONTROLLER_FLAG_EMERGENCY) {
      // Make sure that the emergency sensors were not processed before
      if (emergency_sensors.read == NOT_READ) {
        emergency_sensors.read = READ;

        // Register/clean the emergency causes
        if (emergency_sensors.stopButton)
          system_mode_status.emergency_cause |= STOP_BUTTON;
        else
          system_mode_status.emergency_cause &= ~STOP_BUTTON;

        if (emergency_sensors.bumper)
          system_mode_status.emergency_cause |= BUMPER;
        else
          system_mode_status.emergency_cause &= ~BUMPER;

        /*if(emergency_sensors.floorSensor)
        system_mode_status.emergency_cause |= FLOOR;
else
        system_mode_status.emergency_cause &= ~FLOOR;*/

        if (emergency_sensors.temperature[0])
          system_mode_status.emergency_cause |= OVERHEAT_BATTERY;
        else
          system_mode_status.emergency_cause &= ~OVERHEAT_BATTERY;

        if (emergency_sensors.temperature[1])
          system_mode_status.emergency_cause |= OVERHEAT_LEFT_MOTOR;
        else
          system_mode_status.emergency_cause &= ~OVERHEAT_LEFT_MOTOR;

        if (emergency_sensors.temperature[2])
          system_mode_status.emergency_cause |= OVERHEAT_RIGHT_MOTOR;
        else
          system_mode_status.emergency_cause &= ~OVERHEAT_RIGHT_MOTOR;

        if (emergency_sensors.motorsOvercurrent[0])
          system_mode_status.emergency_cause |= OVERCURRENT_LEFT_MOTOR;
        else
          system_mode_status.emergency_cause &= ~OVERCURRENT_LEFT_MOTOR;

        if (emergency_sensors.motorsOvercurrent[1])
          system_mode_status.emergency_cause |= OVERCURRENT_RIGHT_MOTOR;
        else
          system_mode_status.emergency_cause &= ~OVERCURRENT_RIGHT_MOTOR;
      }
    }

    // Check if it is set any emergency, if yes, put the system in EMERGENCY
    // status
    if (system_mode_status.emergency_cause & EMERGENCY_MASK) {
      // When it enter in emergency for the first time, register the current
      // MODE
      if (cEnteredInEmergency == 0) {
        // cOldMode = system_mode_status.mode;
        cEnteredInEmergency = 1;

        // Stop motors immediately
        /*motor_cmd.read = NOT_READ;
motor_cmd.cmd = STOP_CMD;
motor_cmd.leftWheel = 0;
motor_cmd.rightWheel = 0;

// Send a ThreadFlag to Motors Controller to signal that a new motor command
available osThreadFlagsSet(MotorControllerTaskHandle,
MOTOR_CONTROLLER_NEW_COMMAND);*/
      }

      // Update the system state
      system_mode_status.emergency_status = EMERGENCY;

      if (system_mode_status.mode == ROS) system_mode_status.mode = FREE;

      // Change the mode to LOCAL
      // cMode = LOCAL;//cMode = LOCAL;
      //  Send a ThreadFlag to System controller to signal that the mode has
      //  changed
      // osThreadFlagsSet(SystemControllerTaskHandle,
      // SYSTEM_CONTROLLER_FLAG_MODE);

    } else {
      system_mode_status.emergency_status = SAFE;

      // When it went back from emergency for the first time, recover the old
      // mode
      if (cEnteredInEmergency == 1) {
        // system_mode_status.mode = cOldMode;
        cEnteredInEmergency = 0;

        // Stop motors immediately
        /*motor_cmd.read = NOT_READ;
motor_cmd.cmd = RUN_CMD;
motor_cmd.leftWheel = 0;
motor_cmd.rightWheel = 0;

// Send a ThreadFlag to Motors Controller to signal that a new motor command
available osThreadFlagsSet(MotorControllerTaskHandle,
MOTOR_CONTROLLER_NEW_COMMAND);*/

        /*ROS_cmd.read = NOT_READ;
ROS_cmd.leftWheel = 0;
ROS_cmd.rightWheel = 0;

// Send a ThreadFlag to System controller to sinalize that a new ROS command is
available osThreadFlagsSet(SystemControllerTaskHandle,
SYSTEM_CONTROLLER_FLAG_ROS_CMD);

local_cmd.read = NOT_READ;
local_cmd.leftWheel = 0;
local_cmd.rightWheel = 0;*/
      }
    }

    // Check if the system will enter or leave in PRE_EMERCY Mode due
    // ultrassound obstacle identification Check if ultrassonics are being
    // updated
    // Acquire the mutex
    ultrassonicSensorsStruct* ultrassonic_sensors;
    if (mpmc_read_start(&ultrassonic_sensors_mpmc, ultrassonic_sensors_mpmc_bitfield, 10,
                        (void**)&ultrassonic_sensors) == MPMC_OK) {
      if (ultrassonic_sensors->ultrassonicSensors[0] < ULTRASSOUND_THRESHOLD)
        system_mode_status.emergency_cause |= ULTRASSOUND_FRONT;
      else
        system_mode_status.emergency_cause &= ~ULTRASSOUND_FRONT;

      if (ultrassonic_sensors->ultrassonicSensors[1] < ULTRASSOUND_THRESHOLD)
        system_mode_status.emergency_cause |= ULTRASSOUND_LEFT;
      else
        system_mode_status.emergency_cause &= ~ULTRASSOUND_LEFT;

      if (ultrassonic_sensors->ultrassonicSensors[2] < ULTRASSOUND_THRESHOLD)
        system_mode_status.emergency_cause |= ULTRASSOUND_RIGHT;
      else
        system_mode_status.emergency_cause &= ~ULTRASSOUND_RIGHT;

      if (ultrassonic_sensors->ultrassonicSensors[3] < ULTRASSOUND_THRESHOLD)
        system_mode_status.emergency_cause |= ULTRASSOUND_BACK;
      else
        system_mode_status.emergency_cause &= ~ULTRASSOUND_BACK;
      mpmc_read_end(&ultrassonic_sensors_mpmc);
    }

    // Check if the system will enter in pre emergency mode due laser obtacle
    // identification Check if lasers are being updated
    laserSensorsStruct* laser_sensors_struct;
    if (mpmc_read_start(&laser_mpmc, laser_mpmc_bitfield, 10, (void**)&laser_sensors_struct) == MPMC_OK) {
      if (laser_sensors_struct->laserSensors[0] < LASER_THRESHOLD)
        system_mode_status.emergency_cause |= LASER_FRONT_LEFT;
      else
        system_mode_status.emergency_cause &= ~LASER_FRONT_LEFT;

      if (laser_sensors_struct->laserSensors[1] < LASER_THRESHOLD)
        system_mode_status.emergency_cause |= LASER_FRONT_RIGHT;
      else
        system_mode_status.emergency_cause &= ~LASER_FRONT_RIGHT;

      if (laser_sensors_struct->laserSensors[2] < LASER_THRESHOLD)
        system_mode_status.emergency_cause |= LASER_LEFT_LEFT;
      else
        system_mode_status.emergency_cause &= ~LASER_LEFT_LEFT;

      if (laser_sensors_struct->laserSensors[3] < LASER_THRESHOLD)
        system_mode_status.emergency_cause |= LASER_LEFT_RIGHT;
      else
        system_mode_status.emergency_cause &= ~LASER_LEFT_RIGHT;

      if (laser_sensors_struct->laserSensors[4] < LASER_THRESHOLD)
        system_mode_status.emergency_cause |= LASER_RIGHT_LEFT;
      else
        system_mode_status.emergency_cause &= ~LASER_RIGHT_LEFT;

      if (laser_sensors_struct->laserSensors[5] < LASER_THRESHOLD)
        system_mode_status.emergency_cause |= LASER_RIGHT_LEFT;
      else
        system_mode_status.emergency_cause &= ~LASER_RIGHT_LEFT;

      if (laser_sensors_struct->laserSensors[6] < LASER_THRESHOLD)
        system_mode_status.emergency_cause |= LASER_BACK_LEFT;
      else
        system_mode_status.emergency_cause &= ~LASER_BACK_LEFT;

      if (laser_sensors_struct->laserSensors[7] < LASER_THRESHOLD)
        system_mode_status.emergency_cause |= LASER_BACK_RIGHT;
      else
        system_mode_status.emergency_cause &= ~LASER_BACK_RIGHT;

      // Release mutex
      // osMutexRelease(laserMutexHandle);
      mpmc_write_end(&laser_mpmc);
    }

    // If the system is not in EMERGENCY put the system in SAFE or PRE_EMERGECY
    // Mode
    if (system_mode_status.emergency_status != EMERGENCY) {
      if (system_mode_status.emergency_cause & PRE_EMERGENCY_MASK)
        system_mode_status.emergency_status = PRE_EMERGENCY;
      else
        system_mode_status.emergency_status = SAFE;
    }

    // If the system in EMERGENCY status and EMERGENCY is enabled, stops the
    // motors
    if ((system_mode_status.emergency_status == EMERGENCY) && EMERGENCY_ENABLE) {
      // Stop motors immediately
      cMotorCmd = STOP_CMD;
      motorLeftCmd = 0;
      motorRightCmd = 0;

      // Send a ThreadFlag to Motors Controller to signal that a new motor
      // command available
      osThreadFlagsSet(MotorControllerTaskHandle, MOTOR_CONTROLLER_NEW_COMMAND);
    }
    // The system is not in emergency or EMERGENCY is disabled
    // Since the system is NOT in EMERGENCY status get the motors commands from
    // ROS or LOCAL, FREE or CALIBRATION
    // Get the ROS commands,
    else if (system_mode_status.mode == ROS) {
      // Check if there is a new command from ROS
      if (threadFlags == SYSTEM_CONTROLLER_FLAG_ROS_CMD) {
        // Make sure this message was not processed before
        if (ROS_cmd.read == NOT_READ) {
          ROS_cmd.read = READ;
          cMotorCmd = RUN_CMD;
          motorLeftCmd = ROS_cmd.leftWheel;
          motorRightCmd = ROS_cmd.rightWheel;
        }
      }
    }
    // Get the LOCAL commands,
    else if (system_mode_status.mode == LOCAL) {
      // Check if there is a new command from buttons
      // if(threadFlags == SYSTEM_CONTROLLER_FLAG_JOYSTICK_CMD)
      //{
      // Make sure this message was not processed before
      if (local_cmd.read == NOT_READ) {
        local_cmd.read = READ;
        cMotorCmd = RUN_CMD;
        motorLeftCmd = local_cmd.leftWheel;
        motorRightCmd = local_cmd.rightWheel;
      }
      //}
    }
    // Gets the callibration commands
    else if (system_mode_status.mode == CALIBRATING) {
      // TODO: get the command from calibration functions (to be implemented in
      // a state machine)

      // motorLeftCmd = ????;
      // motorRightCmd = ????;
    }
    // Left the motors free
    else if (system_mode_status.mode == FREE) {
      // Make sure this message was not processed before
      if (local_cmd.read == NOT_READ) {
        local_cmd.read = READ;
        motorLeftCmd = local_cmd.leftWheel;
        motorRightCmd = local_cmd.rightWheel;
        if ((motorLeftCmd == 0) && (motorRightCmd == 0))
          cMotorCmd = FREE_CMD;
        else
          cMotorCmd = RUN_CMD;
      }
    } else if (system_mode_status.mode == LOCKED) {
      // Make sure this message was not processed before
      if (local_cmd.read == NOT_READ) {
        local_cmd.read = READ;
        cMotorCmd = RUN_CMD;  // STOP_CMD;
        motorLeftCmd = 0;
        motorRightCmd = 0;
      }
    }

    // Send the command to the Motors
    motor_cmd.read = NOT_READ;
    motor_cmd.cmd = cMotorCmd;
    motor_cmd.leftWheel = motorLeftCmd;
    motor_cmd.rightWheel = motorRightCmd;

    // Send a ThreadFlag to Motors Controller to signal that a new motor command
    // available
    osThreadFlagsSet(MotorControllerTaskHandle, MOTOR_CONTROLLER_NEW_COMMAND);

    osMutexAcquire(statusMutexHandle, osWaitForever);
    // TODO: update the global status
    osMutexRelease(statusMutexHandle);

    // TODO: send the mode and emergency status info to the LED, LCD, and buzzer

    osMutexAcquire(LCDDataMutexHandle, osWaitForever);
    // TODO: send the mode, emergency status an battery level info to the LED,
    // LCD, and buzzer Write: LCD_LED_buzzer_data.leds[0] //red
    // LCD_LED_buzzer_data.leds[1] //yellow
    // LCD_LED_buzzer_data.leds[2] //green
    // LCD_LED_buzzer_data.buzzer
    // LCD_LED_buzzer_data.msgDisplayLine1
    // LCD_LED_buzzer_data.msgDisplayLine2
    // LCD_LED_buzzer_data.msgDisplayLine3
    // LCD_LED_buzzer_data.msgDisplayLine4
    osMutexRelease(LCDDataMutexHandle);
  }
  /* USER CODE END SystemController */
}
