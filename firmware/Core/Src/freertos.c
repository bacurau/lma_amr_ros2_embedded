/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * File Name          : freertos.c
 * Description        : Code for freertos applications
 ******************************************************************************
 * @attention
 *
 * <h2><center>&copy; Copyright (c) 2020 STMicroelectronics.
 * All rights reserved.</center></h2>
 *
 * This software component is licensed by ST under Ultimate Liberty license
 * SLA0044, the "License"; You may not use this file except in compliance with
 * the License. You may obtain a copy of the License at:
 *                             www.st.com/SLA0044
 *
 ******************************************************************************
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
typedef StaticTask_t osStaticThreadDef_t;
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
/* USER CODE END Variables */
/* Definitions for DefaultTask */
osThreadId_t DefaultTaskHandle;
uint32_t DefaultTaskBuffer[ 64 ];
osStaticThreadDef_t DefaultTaskControlBlock;
const osThreadAttr_t DefaultTask_attributes = {
  .name = "DefaultTask",
  .cb_mem = &DefaultTaskControlBlock,
  .cb_size = sizeof(DefaultTaskControlBlock),
  .stack_mem = &DefaultTaskBuffer[0],
  .stack_size = sizeof(DefaultTaskBuffer),
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for ROSCommunicationTask */
osThreadId_t ROSCommunicationTaskHandle;
uint32_t ROSCommunicationTaskBuffer[ 32000 ];
osStaticThreadDef_t ROSCommunicationTaskControlBlock;
const osThreadAttr_t ROSCommunicationTask_attributes = {
  .name = "ROSCommunicationTask",
  .cb_mem = &ROSCommunicationTaskControlBlock,
  .cb_size = sizeof(ROSCommunicationTaskControlBlock),
  .stack_mem = &ROSCommunicationTaskBuffer[0],
  .stack_size = sizeof(ROSCommunicationTaskBuffer),
  .priority = (osPriority_t) osPriorityAboveNormal5,
};
/* Definitions for InitializeSystemTask */
osThreadId_t InitializeSystemTaskHandle;
const osThreadAttr_t InitializeSystemTask_attributes = {
  .name = "InitializeSystemTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityRealtime,
};
/* Definitions for ButtonsControllerTask */
osThreadId_t ButtonsControllerTaskHandle;
uint32_t ButtonsControllerTaskBuffer[ 2048 ];
osStaticThreadDef_t ButtonsControllerTaskControlBlock;
const osThreadAttr_t ButtonsControllerTask_attributes = {
  .name = "ButtonsControllerTask",
  .cb_mem = &ButtonsControllerTaskControlBlock,
  .cb_size = sizeof(ButtonsControllerTaskControlBlock),
  .stack_mem = &ButtonsControllerTaskBuffer[0],
  .stack_size = sizeof(ButtonsControllerTaskBuffer),
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for LcdAndLedControllerTask */
osThreadId_t LcdAndLedControllerTaskHandle;
uint32_t LcdAndLedControllerTaskBuffer[ 2048 ];
osStaticThreadDef_t LcdAndLedControllerTaskControlBlock;
const osThreadAttr_t LcdAndLedControllerTask_attributes = {
  .name = "LcdAndLedControllerTask",
  .cb_mem = &LcdAndLedControllerTaskControlBlock,
  .cb_size = sizeof(LcdAndLedControllerTaskControlBlock),
  .stack_mem = &LcdAndLedControllerTaskBuffer[0],
  .stack_size = sizeof(LcdAndLedControllerTaskBuffer),
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for SystemControllerTask */
osThreadId_t SystemControllerTaskHandle;
uint32_t SystemControllerTaskBuffer[ 4096 ];
osStaticThreadDef_t SystemControllerTaskControlBlock;
const osThreadAttr_t SystemControllerTask_attributes = {
  .name = "SystemControllerTask",
  .cb_mem = &SystemControllerTaskControlBlock,
  .cb_size = sizeof(SystemControllerTaskControlBlock),
  .stack_mem = &SystemControllerTaskBuffer[0],
  .stack_size = sizeof(SystemControllerTaskBuffer),
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for MotorControllerTask */
osThreadId_t MotorControllerTaskHandle;
uint32_t MotorControllerTaskBuffer[ 4096 ];
osStaticThreadDef_t MotorControllerTaskControlBlock;
const osThreadAttr_t MotorControllerTask_attributes = {
  .name = "MotorControllerTask",
  .cb_mem = &MotorControllerTaskControlBlock,
  .cb_size = sizeof(MotorControllerTaskControlBlock),
  .stack_mem = &MotorControllerTaskBuffer[0],
  .stack_size = sizeof(MotorControllerTaskBuffer),
  .priority = (osPriority_t) osPriorityRealtime,
};
/* Definitions for SensorsReadingTask */
osThreadId_t SensorsReadingTaskHandle;
uint32_t SensorsReadingTaskBuffer[ 2048 ];
osStaticThreadDef_t SensorsReadingTaskControlBlock;
const osThreadAttr_t SensorsReadingTask_attributes = {
  .name = "SensorsReadingTask",
  .cb_mem = &SensorsReadingTaskControlBlock,
  .cb_size = sizeof(SensorsReadingTaskControlBlock),
  .stack_mem = &SensorsReadingTaskBuffer[0],
  .stack_size = sizeof(SensorsReadingTaskBuffer),
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for JoystickTask */
osThreadId_t JoystickTaskHandle;
uint32_t JoystickTaskBuffer[ 512 ];
osStaticThreadDef_t JoystickTaskControlBlock;
const osThreadAttr_t JoystickTask_attributes = {
  .name = "JoystickTask",
  .cb_mem = &JoystickTaskControlBlock,
  .cb_size = sizeof(JoystickTaskControlBlock),
  .stack_mem = &JoystickTaskBuffer[0],
  .stack_size = sizeof(JoystickTaskBuffer),
  .priority = (osPriority_t) osPriorityHigh7,
};
/* Definitions for MonitorTask */
osThreadId_t MonitorTaskHandle;
uint32_t MonitorTaskBuffer[ 1024 ];
osStaticThreadDef_t MonitorTaskControlBlock;
const osThreadAttr_t MonitorTask_attributes = {
  .name = "MonitorTask",
  .cb_mem = &MonitorTaskControlBlock,
  .cb_size = sizeof(MonitorTaskControlBlock),
  .stack_mem = &MonitorTaskBuffer[0],
  .stack_size = sizeof(MonitorTaskBuffer),
  .priority = (osPriority_t) osPriorityRealtime7,
};
/* Definitions for tusbTask */
osThreadId_t tusbTaskHandle;
uint32_t tusbTaskBuffer[ 2048 ];
osStaticThreadDef_t tusbTaskControlBlock;
const osThreadAttr_t tusbTask_attributes = {
  .name = "tusbTask",
  .cb_mem = &tusbTaskControlBlock,
  .cb_size = sizeof(tusbTaskControlBlock),
  .stack_mem = &tusbTaskBuffer[0],
  .stack_size = sizeof(tusbTaskBuffer),
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for sensorAcquisitionTimer */
osTimerId_t sensorAcquisitionTimerHandle;
const osTimerAttr_t sensorAcquisitionTimer_attributes = {
  .name = "sensorAcquisitionTimer"
};
/* Definitions for statusMutex */
osMutexId_t statusMutexHandle;
const osMutexAttr_t statusMutex_attributes = {
  .name = "statusMutex"
};
/* Definitions for ROSCmdMutex */
osMutexId_t ROSCmdMutexHandle;
const osMutexAttr_t ROSCmdMutex_attributes = {
  .name = "ROSCmdMutex"
};
/* Definitions for LCDDataMutex */
osMutexId_t LCDDataMutexHandle;
const osMutexAttr_t LCDDataMutex_attributes = {
  .name = "LCDDataMutex"
};
/* Definitions for calibrationVariablesMutex */
osMutexId_t calibrationVariablesMutexHandle;
const osMutexAttr_t calibrationVariablesMutex_attributes = {
  .name = "calibrationVariablesMutex"
};
/* Definitions for encoderMutex */
osMutexId_t encoderMutexHandle;
const osMutexAttr_t encoderMutex_attributes = {
  .name = "encoderMutex"
};
/* Definitions for imuMutex */
osMutexId_t imuMutexHandle;
const osMutexAttr_t imuMutex_attributes = {
  .name = "imuMutex"
};
/* Definitions for ultrasonicMutex */
osMutexId_t ultrasonicMutexHandle;
const osMutexAttr_t ultrasonicMutex_attributes = {
  .name = "ultrasonicMutex"
};
/* Definitions for laserMutex */
osMutexId_t laserMutexHandle;
const osMutexAttr_t laserMutex_attributes = {
  .name = "laserMutex"
};
/* Definitions for batteryStatusMutex */
osMutexId_t batteryStatusMutexHandle;
const osMutexAttr_t batteryStatusMutex_attributes = {
  .name = "batteryStatusMutex"
};
/* Definitions for temperatureMutex */
osMutexId_t temperatureMutexHandle;
const osMutexAttr_t temperatureMutex_attributes = {
  .name = "temperatureMutex"
};
/* Definitions for leftMotorMutex */
osMutexId_t leftMotorMutexHandle;
const osMutexAttr_t leftMotorMutex_attributes = {
  .name = "leftMotorMutex"
};
/* Definitions for rightMotorMutex */
osMutexId_t rightMotorMutexHandle;
const osMutexAttr_t rightMotorMutex_attributes = {
  .name = "rightMotorMutex"
};
/* Definitions for odometryMutex */
osMutexId_t odometryMutexHandle;
const osMutexAttr_t odometryMutex_attributes = {
  .name = "odometryMutex"
};
/* Definitions for voltageCurrentMutex */
osMutexId_t voltageCurrentMutexHandle;
const osMutexAttr_t voltageCurrentMutex_attributes = {
  .name = "voltageCurrentMutex"
};
/* Definitions for wakeUpEventFlag */
osEventFlagsId_t wakeUpEventFlagHandle;
const osEventFlagsAttr_t wakeUpEventFlag_attributes = {
  .name = "wakeUpEventFlag"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
/* USER CODE END FunctionPrototypes */

void default_task(void *argument);
extern void ros_communication_task(void *argument);
extern void initialize_system_task(void *argument);
extern void buttons_controller_task(void *argument);
extern void lcd_and_led_controller_task(void *argument);
extern void SystemController(void *argument);
extern void motors_controller_task(void *argument);
extern void sensors_reading_task(void *argument);
extern void joystick_task(void *argument);
extern void monitor_task(void *argument);
extern void tusb_task(void *argument);
extern void sensorAcquisitionTimerCallback(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* Hook prototypes */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName);
void vApplicationMallocFailedHook(void);

/* USER CODE BEGIN 4 */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName)
{
   /* Run time stack overflow checking is performed if
   configCHECK_FOR_STACK_OVERFLOW is defined to 1 or 2. This hook function is
   called if a stack overflow is detected. */
   __asm__("BKPT");
   while(1);
}
/* USER CODE END 4 */

/* USER CODE BEGIN 5 */
void vApplicationMallocFailedHook(void)
{
   /* vApplicationMallocFailedHook() will only be called if
   configUSE_MALLOC_FAILED_HOOK is set to 1 in FreeRTOSConfig.h. It is a hook
   function that will get called if a call to pvPortMalloc() fails.
   pvPortMalloc() is called internally by the kernel whenever a task, queue,
   timer or semaphore is created. It is also called by various parts of the
   demo application. If heap_1.c or heap_2.c are used, then the size of the
   heap available to pvPortMalloc() is defined by configTOTAL_HEAP_SIZE in
   FreeRTOSConfig.h, and the xPortGetFreeHeapSize() API function can be used
   to query the size of free heap space that remains (although it does not
   provide information on how the remaining heap might be fragmented). */
   __asm__("BKPT");
   while(1);
}
/* USER CODE END 5 */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  /* USER CODE END Init */
  /* Create the mutex(es) */
  /* creation of statusMutex */
  statusMutexHandle = osMutexNew(&statusMutex_attributes);

  /* creation of ROSCmdMutex */
  ROSCmdMutexHandle = osMutexNew(&ROSCmdMutex_attributes);

  /* creation of LCDDataMutex */
  LCDDataMutexHandle = osMutexNew(&LCDDataMutex_attributes);

  /* creation of calibrationVariablesMutex */
  calibrationVariablesMutexHandle = osMutexNew(&calibrationVariablesMutex_attributes);

  /* creation of encoderMutex */
  encoderMutexHandle = osMutexNew(&encoderMutex_attributes);

  /* creation of imuMutex */
  imuMutexHandle = osMutexNew(&imuMutex_attributes);

  /* creation of ultrasonicMutex */
  ultrasonicMutexHandle = osMutexNew(&ultrasonicMutex_attributes);

  /* creation of laserMutex */
  laserMutexHandle = osMutexNew(&laserMutex_attributes);

  /* creation of batteryStatusMutex */
  batteryStatusMutexHandle = osMutexNew(&batteryStatusMutex_attributes);

  /* creation of temperatureMutex */
  temperatureMutexHandle = osMutexNew(&temperatureMutex_attributes);

  /* creation of leftMotorMutex */
  leftMotorMutexHandle = osMutexNew(&leftMotorMutex_attributes);

  /* creation of rightMotorMutex */
  rightMotorMutexHandle = osMutexNew(&rightMotorMutex_attributes);

  /* creation of odometryMutex */
  odometryMutexHandle = osMutexNew(&odometryMutex_attributes);

  /* creation of voltageCurrentMutex */
  voltageCurrentMutexHandle = osMutexNew(&voltageCurrentMutex_attributes);

  /* USER CODE BEGIN RTOS_MUTEX */
	/* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
	/* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* Create the timer(s) */
  /* creation of sensorAcquisitionTimer */
  sensorAcquisitionTimerHandle = osTimerNew(sensorAcquisitionTimerCallback, osTimerPeriodic, NULL, &sensorAcquisitionTimer_attributes);

  /* USER CODE BEGIN RTOS_TIMERS */
	/* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
	/* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of DefaultTask */
  DefaultTaskHandle = osThreadNew(default_task, NULL, &DefaultTask_attributes);

  /* creation of ROSCommunicationTask */
  ROSCommunicationTaskHandle = osThreadNew(ros_communication_task, NULL, &ROSCommunicationTask_attributes);

  /* creation of InitializeSystemTask */
  InitializeSystemTaskHandle = osThreadNew(initialize_system_task, NULL, &InitializeSystemTask_attributes);

  /* creation of ButtonsControllerTask */
  ButtonsControllerTaskHandle = osThreadNew(buttons_controller_task, NULL, &ButtonsControllerTask_attributes);

  /* creation of LcdAndLedControllerTask */
  LcdAndLedControllerTaskHandle = osThreadNew(lcd_and_led_controller_task, NULL, &LcdAndLedControllerTask_attributes);

  /* creation of SystemControllerTask */
  SystemControllerTaskHandle = osThreadNew(SystemController, NULL, &SystemControllerTask_attributes);

  /* creation of MotorControllerTask */
  MotorControllerTaskHandle = osThreadNew(motors_controller_task, NULL, &MotorControllerTask_attributes);

  /* creation of SensorsReadingTask */
  SensorsReadingTaskHandle = osThreadNew(sensors_reading_task, NULL, &SensorsReadingTask_attributes);

  /* creation of JoystickTask */
  JoystickTaskHandle = osThreadNew(joystick_task, NULL, &JoystickTask_attributes);

  /* creation of MonitorTask */
  MonitorTaskHandle = osThreadNew(monitor_task, NULL, &MonitorTask_attributes);

  /* creation of tusbTask */
  tusbTaskHandle = osThreadNew(tusb_task, NULL, &tusbTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
	/* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* creation of wakeUpEventFlag */
  wakeUpEventFlagHandle = osEventFlagsNew(&wakeUpEventFlag_attributes);

  /* USER CODE BEGIN RTOS_EVENTS */
	/* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_default_task */
// This function only exists since the default task of the FreeRTOS STM
// implementation can't be declared as extern, this task literary does nothing
// and delets itself.
/* USER CODE END Header_default_task */
void default_task(void *argument)
{
  /* USER CODE BEGIN default_task */
  vTaskDelete(NULL);
  /* USER CODE END default_task */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
/* USER CODE END Application */

