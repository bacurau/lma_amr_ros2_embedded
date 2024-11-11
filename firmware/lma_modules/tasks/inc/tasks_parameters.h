#pragma once
#include "FreeRTOS.h"


#define kMaxNumberOfTasks (10)


#define kSensorsReadingTaskDelayTicks (pdMS_TO_TICKS(50))
#define kMonitorTaskDelayTicks (pdMS_TO_TICKS(10))