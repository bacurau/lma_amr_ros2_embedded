// Private includes.
// C std
#include <assert.h>
#include <string.h>

// RTOS
#include "FreeRTOS.h"
#include "cmsis_os2.h"

// STM32
#include "adc.h"
#include "i2c.h"
#include "main.h"
#include "tim.h"

// Own code
#include "LIDAR-Lite_v3.h"
#include "monitor.h"
#include "motors_controller.h"
#include "mpmc.h"
#include "os_flags.h"
#include "os_handles.h"
#include "parameters.h"
#include "shared_data.h"
#include "tasks_parameters.h"

// private functions
static void checkEmergencySensors(void);

// private variables:
// Emergency sensors
static char cBumper = 0, cStop = 0, cFloor = 0;

// Battery variables
static double dVolAvg = 0, dCurAvg = 0, dVolAvgStopped = 0;
static unsigned int uiContAvg = 0, uiContAvgStopped = 0;

// LIDAR-Lite variables
static int iDists[NUMBER_LIDAR_LITE];

mpmc_bitfield motors_mpmc_bitfield = 0;
mpmc_bitfield temp_sensors_mpmc_bitfield = 0;

// Public variables
unsigned short int sADC1[5], sADC2[4], sADC3[5];

// Functions

/* USER CODE BEGIN Header_SensorsReading */
/**
 * @brief Function implementing the SensorsReadingTask thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_SensorsReading */
void sensors_reading_task(void *argument) {
  /* USER CODE BEGIN SensorsReading */

  encoderStruct temp_encoder_data;
  // uint8_int16_union ui8Ui16Aux;
  // unsigned char ucCount;

  HAL_GPIO_WritePin(IN_OUT_JETSON_ARM2_GPIO_Port, IN_OUT_JETSON_ARM2_Pin, 1);

  // Wait for wakeUpEventFlag set by InitializeSystem task
  osEventFlagsWait(wakeUpEventFlagHandle, WAKE_UP_EVENT_FLAG, osFlagsNoClear, osWaitForever);

  // TODO: Initialize sensors

  // Initializing analog sensors: 4x ultrassonic, Battery Voltage and Battery
  // Current Calibrating ADCs
  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET_LINEARITY, ADC_SINGLE_ENDED) != HAL_OK) {
    /* Calibration Error */
    Error_Handler();
  }
  if (HAL_ADCEx_Calibration_Start(&hadc2, ADC_CALIB_OFFSET_LINEARITY, ADC_SINGLE_ENDED) != HAL_OK) {
    /* Calibration Error */
    Error_Handler();
  }
  if (HAL_ADCEx_Calibration_Start(&hadc3, ADC_CALIB_OFFSET_LINEARITY, ADC_SINGLE_ENDED) != HAL_OK) {
    /* Calibration Error */
    Error_Handler();
  }
  // Starting ADCs in DMA mode (the conversion results are stored automatically
  // in sADC1, sADC2 e sADC3)
  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)sADC1, 5) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_ADC_Start_DMA(&hadc2, (uint32_t *)sADC2, 4) != HAL_OK) {
    Error_Handler();
  }
  /*if(HAL_ADC_Start_DMA(&hadc3, (uint32_t *)sADC3, 5)!= HAL_OK)
{
    Error_Handler();
}*/
  /*HAL_ADC_Start_IT(&hadc1);
HAL_ADC_Start_IT(&hadc2);*/
  HAL_ADC_Start_IT(&hadc3);

  ////////////////////////////////////////////
  battery_sctruct.dConsumedPower = 0;

  // Initializing I2C sensors: 8x mini lidar, 12x INA219(voltage and current),
  // 4x LM75 (temperature)

  // 8x mini lidar i2c 2
  // Code to discover the mini-lidar ID
  /*unsigned char id[2];
lidar_reset(&hi2c2, LIDAR_DEFAULT_ADDR);
lidar_getI2CID(id);*/

  // Reset all mini lidars
  lidar_reset(&hi2c2, LIDAR_DEFAULT_ADDR);
  // Initialize all mini lidars in Mode 7
  // Mode 7: Low speed, VERY low sensitivity detection, low erroneous
  // measurements
  lidar_init(&hi2c2, 7, LIDAR_DEFAULT_ADDR);
  // Set an specific addres to each mini lidar
  // The number of mini-lidars is defined in the file, LIDAR-Lite_v3_.h, in the
  // variable NUMBER_LIDAR_LITE The addresses of mini lidares are defined in
  // the file, LIDAR-Lite_v3_.c, in the variable LIDAR_LITE_UNIT_ID
  lidar_setI2Caddr_all(0);

  // 12x INA219 (voltage and current)
  // INA219Init (&hi2c1);

  // 4x LM75 (temperature)
  // LM75Init (&hi2c3);

  // Initializing SPI sensor: IMU Analog Devices
  //  TODO:

  // start encoder timers
  HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);

  // Start timer used by wheel speed calculation
  HAL_TIM_Base_Start(&htim2);

  // Start the periodic timer of 20 ms which activate the periodic tasks
  // (Sensors Reading) with interrupts
  // HAL_TIM_Base_Start_IT(&htim7);
  // Software timer option
  osTimerStart(sensorAcquisitionTimerHandle, SENSORS_TIMER_PERIOD);

  // Subscribe to mpmcs
  assert(mpmc_register_for_notification(&motors_mpmc, &motors_mpmc_bitfield) == MPMC_OK);
  assert(mpmc_register_for_notification(&temp_sensors_mpmc, &temp_sensors_mpmc_bitfield) == MPMC_OK);

  monitor_id_t monitor_id = subscribe(kSensorsReadingTaskDelayTicks);

  /* Infinite loop */
  for (;;) {
    loop_end(monitor_id);
    // Wait for the timer to send a periodic event flag (period defined by PUBLISHER_PERIOD_MS)
    osThreadFlagsWait(SENSORS_READING_TIMER_INTERRUPT, osFlagsWaitAny, osWaitForever);
    loop_start(monitor_id);

    bool is_stopped = true;

    // // TODO this is for testing the monitor task:
    // if ((osKernelGetTickCount() / ms_to_ticks(1000)) % 2 == 0) {
    //   osDelay(ms_to_ticks(50));
    // }

    // TEST: change mode when the button is pressed
    /*if(HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin))
{
    HAL_GPIO_TogglePin(IN_OUT_JETSON_ARM2_GPIO_Port, IN_OUT_JETSON_ARM2_Pin);
    HAL_GPIO_TogglePin(LD3_GPIO_Port, LD3_Pin);
}*/

    // Blink the LED2 (orange) for debugging
    // HAL_GPIO_TogglePin(LD2_GPIO_Port , LD2_Pin);

    // Get distances from mini-lidars
    lidar_distance_all(1, iDists);
    // Check if encoders are being used by systemController or sensorsReading
    // tasks

    laserSensorsStruct *laser_sensors_struct = NULL;

    if (mpmc_write_start(&laser_mpmc, 10, (void **)&laser_sensors_struct) == MPMC_OK) {
      laser_sensors_struct->laserSensors[0] = ((float)iDists[0] / 100);  // range_front_left_msg
      laser_sensors_struct->laserSensors[1] = ((float)iDists[1] / 100);  // range_front_right_msg
      laser_sensors_struct->laserSensors[2] = ((float)iDists[2] / 100);  // range_left_left_msg
      laser_sensors_struct->laserSensors[3] = ((float)iDists[3] / 100);  // range_left_right_msg
      laser_sensors_struct->laserSensors[4] = ((float)iDists[4] / 100);  // range_right_left_msg
      laser_sensors_struct->laserSensors[5] = ((float)iDists[5] / 100);  // range_right_right_msg
      laser_sensors_struct->laserSensors[6] = ((float)iDists[6] / 100);  // range_back_left_msg
      laser_sensors_struct->laserSensors[7] = ((float)iDists[7] / 100);  // range_back_right_msg
      mpmc_write_end(&laser_mpmc);
    }

    // Get encoders readings
    motorsReadEncoder(&temp_encoder_data);
    // Check if encoders are being used by systemController or sensorsReading
    // tasks

    encoderStruct *encoder_struct = NULL;

    if (mpmc_write_start(&encoder_mpmc, 10, (void **)&encoder_struct) == MPMC_OK) {
      encoder_struct->sent = NO;
      encoder_struct->positionLeft = temp_encoder_data.positionLeft;
      encoder_struct->positionRight = temp_encoder_data.positionRight;
      encoder_struct->velocityLeft = temp_encoder_data.velocityLeft;
      encoder_struct->velocityRight = temp_encoder_data.velocityRight;
      if (encoder_struct->velocityLeft == 0 && encoder_struct->velocityRight == 0) {
        is_stopped = true;
      } else {
        is_stopped = false;
      }
      mpmc_write_end(&encoder_mpmc);
    }

    // Release the mutex

    /*// Get currents and voltages from INA219
INA219readAll(INA219Readings);
// TODO: configure INA219 to measure power consumption

osMutexAcquire(voltageCurrentMutexHandle, osWaitForever);
    voltage_current_sctruct[0].dCurrent = INA219Readings[0].fCurrent;
    voltage_current_sctruct[0].dVoltage = INA219Readings[0].fVoltage;
    voltage_current_sctruct[1].dCurrent = INA219Readings[1].fCurrent;
    voltage_current_sctruct[1].dVoltage = INA219Readings[1].fVoltage;
    voltage_current_sctruct[2].dCurrent = INA219Readings[2].fCurrent;
    voltage_current_sctruct[2].dVoltage = INA219Readings[2].fVoltage;
    voltage_current_sctruct[3].dCurrent = INA219Readings[3].fCurrent;
    voltage_current_sctruct[3].dVoltage = INA219Readings[3].fVoltage;
    voltage_current_sctruct[4].dCurrent = INA219Readings[4].fCurrent;
    voltage_current_sctruct[4].dVoltage = INA219Readings[4].fVoltage;
    voltage_current_sctruct[5].dCurrent = INA219Readings[5].fCurrent;
    voltage_current_sctruct[5].dVoltage = INA219Readings[5].fVoltage;
    voltage_current_sctruct[6].dCurrent = INA219Readings[6].fCurrent;
    voltage_current_sctruct[6].dVoltage = INA219Readings[6].fVoltage;
    voltage_current_sctruct[7].dCurrent = INA219Readings[7].fCurrent;
    voltage_current_sctruct[7].dVoltage = INA219Readings[7].fVoltage;
    voltage_current_sctruct[8].dCurrent = INA219Readings[8].fCurrent;
    voltage_current_sctruct[8].dVoltage = INA219Readings[8].fVoltage;
    voltage_current_sctruct[9].dCurrent = INA219Readings[9].fCurrent;
    voltage_current_sctruct[9].dVoltage = INA219Readings[9].fVoltage;
    voltage_current_sctruct[10].dCurrent = INA219Readings[10].fCurrent;
    voltage_current_sctruct[10].dVoltage = INA219Readings[10].fVoltage;
    voltage_current_sctruct[11].dCurrent = INA219Readings[11].fCurrent;
    voltage_current_sctruct[11].dVoltage = INA219Readings[11].fVoltage;
osMutexRelease(voltageCurrentMutexHandle);

LM75readAll(fTemperatures);


*/

    tempSensorsStruct temp_sensors;
    if (mpmc_write_start(&temp_sensors_mpmc, 10, (void **)&temp_sensors) == MPMC_OK) {
      temp_sensors.sent = NO;
      // TODO not sure why this is commented
      // temp_sensors.tempAir = fTemperatures[0];
      // temp_sensors.tempBattery = fTemperatures[1];
      // temp_sensors.tempLeftMotor = fTemperatures[2];
      // temp_sensors.tempRightMotor = fTemperatures[3];
      mpmc_write_end(&temp_sensors_mpmc);
    }
    // Read analog sensors (stored in sADCX[] by DMA)
    //  Check if ultrassonic sensors are being sent
    //  Acquire the mutex
    ultrassonicSensorsStruct *ultrassonic_sensors;
    if (mpmc_write_start(&ultrassonic_sensors_mpmc, 10, (void **)&ultrassonic_sensors) == MPMC_OK) {
      ultrassonic_sensors->sent = NO;
      ultrassonic_sensors->ultrassonicSensors[0] =
          (sADC1[0] * ULTRASSONIC_ANGULAR_COEF + ULTRASSONIC_LINEAR_COEF) / 100;
      ultrassonic_sensors->ultrassonicSensors[1] =
          (sADC2[0] * ULTRASSONIC_ANGULAR_COEF + ULTRASSONIC_LINEAR_COEF) / 100;
      ultrassonic_sensors->ultrassonicSensors[2] =
          (sADC3[0] * ULTRASSONIC_ANGULAR_COEF + ULTRASSONIC_LINEAR_COEF) / 100;
      ultrassonic_sensors->ultrassonicSensors[3] =
          (sADC1[1] * ULTRASSONIC_ANGULAR_COEF + ULTRASSONIC_LINEAR_COEF) / 100;
      mpmc_write_end(&ultrassonic_sensors_mpmc);
    }

    // Read motors current
    // motors_current.sent = NO;
    // motors_current.dleftMotor = sADC1[4]*MOTOR_CURRENT_ANGULAR_COEF +
    // MOTOR_CURRENT_LINEAR_COEF; motors_current.drightMotor =
    // sADC3[4]*MOTOR_CURRENT_ANGULAR_COEF + MOTOR_CURRENT_LINEAR_COEF;

    TEST_LEFT_MOTOR_CURRENT = sADC1[4] * MOTOR_CURRENT_ANGULAR_COEF + MOTOR_CURRENT_LINEAR_COEF;
    TEST_RIGHT_MOTOR_CURRENT = sADC3[4] * MOTOR_CURRENT_ANGULAR_COEF + MOTOR_CURRENT_LINEAR_COEF;

    // Averaging battery samples
    dVolAvg += sADC2[1];
    dCurAvg += sADC3[1];
    uiContAvg++;

    // Averaging battery voltage when the vehicle is stopped
    if (cInitBat == 0 || (is_stopped && motor_cmd.leftWheel == 0 && motor_cmd.rightWheel == 0)) {
      dVolAvgStopped += sADC2[1];
      uiContAvgStopped++;
    }

    if (uiContAvg >= BATTERY_UPDATE_PERIOD_IN_SAMPLES || cInitBat == 0) {
      cInitBat = 1;
      // Calculate the averages
      dVolAvg /= uiContAvg;
      dCurAvg /= uiContAvg;

      osMutexAcquire(batteryStatusMutexHandle, osWaitForever);
      battery_sctruct.sent = NO;
      battery_sctruct.dVoltage = dVolAvg * BATTERY_VOLTAGE_ANGULAR_COEF + BATTERY_VOLTAGE_LINEAR_COEF;
      battery_sctruct.dCurrent = dCurAvg * BATTERY_CURRENT_ANGULAR_COEF + BATTERY_CURRENT_LINEAR_COEF;
      // Check if there was any voltage sample of when the vehicle was
      // stopped (uiContAvgStopped != 0)
      if (uiContAvgStopped) {
        // Calculate the battery voltage when stoped
        dVolAvgStopped =
            (dVolAvgStopped / uiContAvgStopped) * BATTERY_VOLTAGE_ANGULAR_COEF + BATTERY_VOLTAGE_LINEAR_COEF;
        // Estimate the battery charge based on battery when vehicle is
        // stopped
        battery_sctruct.dPercentage =
            (100 * (dVolAvgStopped - BATTERY_MIN_VOLTAGE)) / (BATTERY_MAX_VOLTAGE - BATTERY_MIN_VOLTAGE);
        if (battery_sctruct.dPercentage > 100) battery_sctruct.dPercentage = 100;
        if (battery_sctruct.dPercentage < 0) battery_sctruct.dPercentage = 0;
        battery_sctruct.dCharge = battery_sctruct.dPercentage * BATTERY_CAPACITY / 100;
      }
      osMutexRelease(batteryStatusMutexHandle);

      // Put in zero the variables used for averaging
      dVolAvg = 0;
      dCurAvg = 0;
      uiContAvg = 0;
      dVolAvgStopped = 0;
      uiContAvgStopped = 0;
    }

    // Get Jetson Status (ON/OFF)
    jetson_status.on_off = HAL_GPIO_ReadPin(JETSON_OK_GPIO_Port, JETSON_OK_Pin);

    // Check jetson connection
    if (uiJetsonConnectionCount++ > JETSON_CONNECTION_TIMEOUT_COUNTS) {
      if (ucJetsonConnectedFlag)
        jetson_status.connection = CONECTED;
      else
        jetson_status.connection = DISCONECTED;

      uiJetsonConnectionCount = 0;
      ucJetsonConnectedFlag = DISCONECTED;
    }

    // Get Bumper
    cBumper = HAL_GPIO_ReadPin(Bumper_GPIO_Port, Bumper_Pin);

    // Get Stop Buttorn
    cStop = HAL_GPIO_ReadPin(Stop_Button_GPIO_Port, Stop_Button_Pin);

    // Get Floor Sensor
    cFloor = HAL_GPIO_ReadPin(Floor_Sensor_GPIO_Port, Floor_Sensor_Pin);

    // Check if the system is in emergency state
    checkEmergencySensors();

    // TODO: Reading the other sensors and uptate the sensors scructs using
    // the mutexes
  }
  /* USER CODE END SensorsReading */
}

static void checkEmergencySensors(void) {
  // Read all structs
  motorsCurrentStruct *motors_current_temp = NULL;
  motorsCurrentStruct motors_current = {0};
  if (mpmc_read_start(&motors_mpmc, motors_mpmc_bitfield, 10, (void **)&motors_current_temp) == MPMC_OK) {
    memcpy(&motors_current, motors_current_temp, sizeof(motorsCurrentStruct));
    mpmc_read_end(&motors_mpmc);
  }

  tempSensorsStruct *temp_sensors_temp = NULL;
  tempSensorsStruct temp_sensors = {0};
  if (mpmc_read_start(&temp_sensors_mpmc, temp_sensors_mpmc_bitfield, 10, (void **)&temp_sensors_temp) ==
      MPMC_OK) {
    memcpy(&temp_sensors, temp_sensors_temp, sizeof(tempSensorsStruct));
    mpmc_read_end(&temp_sensors_mpmc);
  }

  // Check if it is emergency due overheat
  osMutexAcquire(statusMutexHandle, osWaitForever);

  // Check if the bumper is active
  if (cBumper) {
    if (emergency_sensors.bumper != EMERGENCY) {
      // Stop Motor
      local_cmd.read = NOT_READ;
      local_cmd.leftWheel = 0;
      local_cmd.rightWheel = 0;
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

      emergency_sensors.bumper = EMERGENCY;
      emergency_sensors.read = NOT_READ;
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
    }
  } else {
    if (emergency_sensors.bumper != SAFE) {
      emergency_sensors.bumper = SAFE;
      emergency_sensors.read = NOT_READ;
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
    }
  }

  // Check if the stop button is active
  if (cStop) {
    if (emergency_sensors.stopButton != EMERGENCY) {
      // Stop Motor
      local_cmd.read = NOT_READ;
      local_cmd.leftWheel = 0;
      local_cmd.rightWheel = 0;
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

      emergency_sensors.stopButton = EMERGENCY;
      emergency_sensors.read = NOT_READ;
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
    }
  } else {
    if (emergency_sensors.stopButton != SAFE) {
      emergency_sensors.stopButton = SAFE;
      emergency_sensors.read = NOT_READ;
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
    }
  }

  // Check if the floor sensor is active
  if (cFloor) {
    if (emergency_sensors.floorSensor != EMERGENCY) {
      // Stop Motor
      local_cmd.read = NOT_READ;
      local_cmd.leftWheel = 0;
      local_cmd.rightWheel = 0;
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

      emergency_sensors.floorSensor = EMERGENCY;
      emergency_sensors.read = NOT_READ;
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
    }
  } else {
    if (emergency_sensors.floorSensor != SAFE) {
      emergency_sensors.floorSensor = SAFE;
      emergency_sensors.read = NOT_READ;
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
    }
  }

  // Check if the battery is overheated
  if (temp_sensors.tempBattery > BATTERY_TEMP_THRESHOLD) {
    if (emergency_sensors.temperature[0] != EMERGENCY) {
      // Stop Motor
      local_cmd.read = NOT_READ;
      local_cmd.leftWheel = 0;
      local_cmd.rightWheel = 0;
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

      emergency_sensors.temperature[0] = EMERGENCY;
      emergency_sensors.read = NOT_READ;
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
    }
  } else {
    if (emergency_sensors.temperature[0] != SAFE) {
      emergency_sensors.temperature[0] = SAFE;
      emergency_sensors.read = NOT_READ;
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
    }
  }

  // Check if the left motor is overheated
  if (temp_sensors.tempLeftMotor > BATTERY_TEMP_THRESHOLD) {
    if (emergency_sensors.temperature[1] != EMERGENCY) {
      // Stop Motor
      local_cmd.read = NOT_READ;
      local_cmd.leftWheel = 0;
      local_cmd.rightWheel = 0;
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

      emergency_sensors.temperature[1] = EMERGENCY;
      emergency_sensors.read = NOT_READ;
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
    }
  } else {
    if (emergency_sensors.temperature[1] != SAFE) {
      emergency_sensors.temperature[1] = SAFE;
      emergency_sensors.read = NOT_READ;
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
    }
  }

  // Check if the right motor is overheated
  if (temp_sensors.tempRightMotor > BATTERY_TEMP_THRESHOLD) {
    if (emergency_sensors.temperature[2] != EMERGENCY) {
      // Stop Motor
      local_cmd.read = NOT_READ;
      local_cmd.leftWheel = 0;
      local_cmd.rightWheel = 0;
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

      emergency_sensors.temperature[2] = EMERGENCY;
      emergency_sensors.read = NOT_READ;
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
    }
  } else {
    if (emergency_sensors.temperature[2] != SAFE) {
      emergency_sensors.temperature[2] = SAFE;
      emergency_sensors.read = NOT_READ;
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
    }
  }

  // Check if the left motor is with overcurrent
  if (motors_current.dleftMotor > MOTOR_CURRENT_THRESHOLD) {
    if (emergency_sensors.motorsOvercurrent[0] != EMERGENCY) {
      // Stop Motor
      local_cmd.read = NOT_READ;
      local_cmd.leftWheel = 0;
      local_cmd.rightWheel = 0;
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

      emergency_sensors.motorsOvercurrent[0] = EMERGENCY;
      emergency_sensors.read = NOT_READ;
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
    }
  } else {
    if (emergency_sensors.motorsOvercurrent[0] != SAFE) {
      emergency_sensors.motorsOvercurrent[0] = SAFE;
      emergency_sensors.read = NOT_READ;
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
    }
  }

  // Check if the right motor is with overcurrent
  if (motors_current.drightMotor > MOTOR_CURRENT_THRESHOLD) {
    if (emergency_sensors.motorsOvercurrent[1] != EMERGENCY) {
      // Stop Motor
      local_cmd.read = NOT_READ;
      local_cmd.leftWheel = 0;
      local_cmd.rightWheel = 0;
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

      emergency_sensors.motorsOvercurrent[1] = EMERGENCY;
      emergency_sensors.read = NOT_READ;
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
    }
  } else {
    if (emergency_sensors.motorsOvercurrent[1] != SAFE) {
      emergency_sensors.motorsOvercurrent[1] = SAFE;
      emergency_sensors.read = NOT_READ;
      osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
    }
  }
  // Release mutex
  osMutexRelease(statusMutexHandle);
}

/* sensorAcquisitionTimerCallback function */
void sensorAcquisitionTimerCallback(void *argument) {
  // Thread flag to start the task sensorsReading
  osThreadFlagsSet(SensorsReadingTaskHandle, SENSORS_READING_TIMER_INTERRUPT);
}
