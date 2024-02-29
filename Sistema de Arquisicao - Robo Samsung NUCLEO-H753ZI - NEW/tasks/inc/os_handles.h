#pragma once

#include "cmsis_os2.h"

extern osThreadId_t SystemControllerTaskHandle;

extern osMutexId_t statusMutexHandle;
extern osMutexId_t batteryStatusMutexHandle;
extern osMutexId_t ultrassonicMutexHandle;
extern osMutexId_t laserMutexHandle;
extern osMutexId_t encoderMutexHandle;
