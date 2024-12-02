#pragma once

#include "cmsis_os2.h"

extern osThreadId_t SystemControllerTaskHandle;
extern osThreadId_t JoystickTaskHandle;
extern osThreadId_t MotorControllerTaskHandle;
extern osThreadId_t SensorsReadingTaskHandle;
extern osThreadId_t ButtonsControllerTaskHandle;
extern osThreadId_t LcdAndLedControllerTaskHandle;
extern osMutexId_t callibrationVariablesMutexHandle;

extern osTimerId_t sensorAcquisitionTimerHandle;

extern osMutexId_t statusMutexHandle;
extern osMutexId_t batteryStatusMutexHandle;
extern osMutexId_t ultrassonicMutexHandle;
// extern osMutexId_t laserMutexHandle;
extern osMutexId_t encoderMutexHandle;
extern osMutexId_t LCDDataMutexHandle;

extern osEventFlagsId_t wakeUpEventFlagHandle;
