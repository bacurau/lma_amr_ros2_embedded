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
#include <stdio.h>
#include <string.h>
#include "microros.h"
#include "motors_controller.h"
#include "LIDAR-Lite_v3.h"
#include "INA219.h"
#include "LM75.h"
#include "lcd_hd44780_i2c.h"
#include "usbh_hid.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

// Code to solve the problem of DMA in STM32H7 - NOT USED
/*#if defined( __ICCARM__ )
  #define DMA_BUFFER \
      _Pragma("location=\".dma_buffer\"")
#else
  #define DMA_BUFFER \
      __attribute__((section(".dma_buffer")))
#endif*/

//#define ADC1_BUFFER_SIZE 32*5 //ADC1 It was used 5 passageway ,  save 32 Group ,  Easy to do average
//#define ADC2_BUFFER_SIZE 32*4 //ADC1 It was used 4 passageway ,  save 32 Group ,  Easy to do average
//#define ADC3_BUFFER_SIZE 32*5 //ADC3 It was used 5 passageway ,  save 32 Group ,  Easy to do average

//32 Byte alignment ( Address + size )
//sADC1 and sADC2 Assign to  AXI SRAM  Of 0x24000000
//sADC3 Assign to  SRAM4  Of 0x38000000
//ALIGN_32BYTES (uint16_t sADC1[ADC1_BUFFER_SIZE]) __attribute__((section(".ARM.__at_0x24000000")));
//ALIGN_32BYTES (uint16_t sADC2[ADC2_BUFFER_SIZE]) __attribute__((section(".ARM.__at_0x24000000")));
//ALIGN_32BYTES (uint16_t sADC3[ADC3_BUFFER_SIZE]) __attribute__((section(".ARM.__at_0x38000000")));
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */


/* Global structs for data exchange */
statusMessageStruct status_message[4];
commandStruct ROS_cmd;
commandStruct local_cmd;
lcdLedBuzzerDataStruct LCD_LED_buzzer_data;
commandStruct motor_cmd;
callibrationVariables callibration_variables;

encoderStruct encoder_struct;
odometryStruct odometry_struct;
imuStruct imu_struct;
ultrassonicSensorsStruct ultrassonic_sensors_struct;
laserSensorsStruct laser_sensors_struct;
tempSensorsStruct temp_sensors_struct;
batteryStruct battery_sctruct;
voltageCurrentStruct voltage_current_sctruct[12];
EmergencySensorsStruct emergency_sensors;
motorsCurrentStruct motors_current;

joystickStruct joystick_state;

/* Global variable used to store, temporarily the Mode (rreceived by buttons or IHM)*/
char cMode;

extern ADC_HandleTypeDef hadc1; //I2C 12x INA219
extern ADC_HandleTypeDef hadc2; //I2C 8x  Mini Lidar
extern ADC_HandleTypeDef hadc3; //I2C 4x  LM75 and a LCD Display
unsigned short int sADC1[5], sADC2[4], sADC3[5];
unsigned char ucCurrentConversion = 0;

extern I2C_HandleTypeDef hi2c1;
extern I2C_HandleTypeDef hi2c2;
extern I2C_HandleTypeDef hi2c3;

extern UART_HandleTypeDef huart1; // left motor
extern UART_HandleTypeDef huart6; // right motor
extern UART_HandleTypeDef huart5; // LCD display - IHM

extern DAC_HandleTypeDef hdac1;   // DAC for alternative motors controller

extern TIM_HandleTypeDef htim7;   // Periodic timer to start the sensors reading
extern TIM_HandleTypeDef htim2;   // Start left encoder timer
extern TIM_HandleTypeDef htim1;   // Start right encoder timer
extern TIM_HandleTypeDef htim3;   // Start timer used by wheel speed calculation

// Jetson status
jetsonStateStruct jetson_status;
unsigned int uiJetsonConnectionCount = 0;
unsigned char ucJetsonConnectedFlag = DISCONECTED;

// Emergency sensors
char cBumper=0, cStop=0, cFloor=0;

// System mode and state
modeStausStruct system_mode_status;

// INA219 variables
INA219Struct INA219Readings[NUMBER_INA219];
// LIDAR-Lite variables
int iDists[NUMBER_LIDAR_LITE];
// LM75 variables
float fTemperatures[NUMBER_LM75];
// Battery variables
double dVolAvg = 0, dCurAvg = 0, dVolAvgStopped = 0;
unsigned int uiContAvg = 0, uiContAvgStopped = 0;

char EMERGENCY_ENABLE = 1;

// Flag to sinalize that the battery level was calculated
char cInitBat = 0;

unsigned char ucIHMReceivBuff[16];
unsigned char ucRXBuff;
unsigned char ucNewCommand;

float TEST_LEFT_MOTOR_CURRENT, TEST_RIGHT_MOTOR_CURRENT;

// External variables used by the USB Host
extern HID_JOY_Info_TypeDef	 joy_info;
extern USBH_HandleTypeDef hUsbHostFS;

/* USER CODE END Variables */
/* Definitions for ROSCommunicationTask */
osThreadId_t ROSCommunicationTaskHandle;
const osThreadAttr_t ROSCommunicationTask_attributes = {
  .name = "ROSCommunicationTask",
  .stack_size = 32000 * 4,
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
const osThreadAttr_t ButtonsControllerTask_attributes = {
  .name = "ButtonsControllerTask",
  .stack_size = 2048 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for LcdAndLedControllerTask */
osThreadId_t LcdAndLedControllerTaskHandle;
const osThreadAttr_t LcdAndLedControllerTask_attributes = {
  .name = "LcdAndLedControllerTask",
  .stack_size = 2048 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for SystemControllerTask */
osThreadId_t SystemControllerTaskHandle;
const osThreadAttr_t SystemControllerTask_attributes = {
  .name = "SystemControllerTask",
  .stack_size = 4096 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for MotorControllerTask */
osThreadId_t MotorControllerTaskHandle;
const osThreadAttr_t MotorControllerTask_attributes = {
  .name = "MotorControllerTask",
  .stack_size = 4096 * 4,
  .priority = (osPriority_t) osPriorityRealtime,
};
/* Definitions for SensorsReadingTask */
osThreadId_t SensorsReadingTaskHandle;
const osThreadAttr_t SensorsReadingTask_attributes = {
  .name = "SensorsReadingTask",
  .stack_size = 2048 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Joystick */
osThreadId_t JoystickHandle;
const osThreadAttr_t Joystick_attributes = {
  .name = "Joystick",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityHigh7,
};
/* Definitions for sensorAcquistionTimer */
osTimerId_t sensorAcquistionTimerHandle;
const osTimerAttr_t sensorAcquistionTimer_attributes = {
  .name = "sensorAcquistionTimer"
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
/* Definitions for callibrationVariablesMutex */
osMutexId_t callibrationVariablesMutexHandle;
const osMutexAttr_t callibrationVariablesMutex_attributes = {
  .name = "callibrationVariablesMutex"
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
/* Definitions for ultrassonicMutex */
osMutexId_t ultrassonicMutexHandle;
const osMutexAttr_t ultrassonicMutex_attributes = {
  .name = "ultrassonicMutex"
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
extern void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);
void checkfSensors(void);
void checkEmergencySensors(void);

// External function used by the USB Host
extern void MX_USB_HOST_Init(void);
/* USER CODE END FunctionPrototypes */

void ROSCommunication(void *argument);
void InitializeSystem(void *argument);
void ButtonsController(void *argument);
void LcdAndLedController(void *argument);
void SystemController(void *argument);
void MotorController(void *argument);
void SensorsReading(void *argument);
void StartJoystick(void *argument);
void sensorAcquistionTimerCallback(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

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

  /* creation of callibrationVariablesMutex */
  callibrationVariablesMutexHandle = osMutexNew(&callibrationVariablesMutex_attributes);

  /* creation of encoderMutex */
  encoderMutexHandle = osMutexNew(&encoderMutex_attributes);

  /* creation of imuMutex */
  imuMutexHandle = osMutexNew(&imuMutex_attributes);

  /* creation of ultrassonicMutex */
  ultrassonicMutexHandle = osMutexNew(&ultrassonicMutex_attributes);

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
  /* creation of sensorAcquistionTimer */
  sensorAcquistionTimerHandle = osTimerNew(sensorAcquistionTimerCallback, osTimerPeriodic, NULL, &sensorAcquistionTimer_attributes);

  /* USER CODE BEGIN RTOS_TIMERS */
	/* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
	/* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of ROSCommunicationTask */
  ROSCommunicationTaskHandle = osThreadNew(ROSCommunication, NULL, &ROSCommunicationTask_attributes);

  /* creation of InitializeSystemTask */
  InitializeSystemTaskHandle = osThreadNew(InitializeSystem, NULL, &InitializeSystemTask_attributes);

  /* creation of ButtonsControllerTask */
  ButtonsControllerTaskHandle = osThreadNew(ButtonsController, NULL, &ButtonsControllerTask_attributes);

  /* creation of LcdAndLedControllerTask */
  LcdAndLedControllerTaskHandle = osThreadNew(LcdAndLedController, NULL, &LcdAndLedControllerTask_attributes);

  /* creation of SystemControllerTask */
  SystemControllerTaskHandle = osThreadNew(SystemController, NULL, &SystemControllerTask_attributes);

  /* creation of MotorControllerTask */
  MotorControllerTaskHandle = osThreadNew(MotorController, NULL, &MotorControllerTask_attributes);

  /* creation of SensorsReadingTask */
  SensorsReadingTaskHandle = osThreadNew(SensorsReading, NULL, &SensorsReadingTask_attributes);

  /* creation of Joystick */
  JoystickHandle = osThreadNew(StartJoystick, NULL, &Joystick_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
	/* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* creation of wakeUpEventFlag */
  wakeUpEventFlagHandle = osEventFlagsNew(&wakeUpEventFlag_attributes);

  /* USER CODE BEGIN RTOS_EVENTS */
	/* add events, ... */

  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_ROSCommunication */
/**
 * @brief  Function implementing the ROSCommunicationTask thread.
 * @param  argument: Not used
 * @retval None
 */
/* USER CODE END Header_ROSCommunication */
void ROSCommunication(void *argument)
{
  /* USER CODE BEGIN ROSCommunication */

	// Wait for wakeUpEventFlag set by InitializeSystem task
	osEventFlagsWait(wakeUpEventFlagHandle, WAKE_UP_EVENT_FLAG, osFlagsNoClear, osWaitForever);

	//micro-ros configuration and operation. This function must never exits
	microrosInit();

	/* Infinite loop */
	for(;;)
	{
		osDelay(1024);// ERROR
	}
  /* USER CODE END ROSCommunication */
}

/* USER CODE BEGIN Header_InitializeSystem */
/**
 * @brief Function implementing the InitializeSystemTask thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_InitializeSystem */
void InitializeSystem(void *argument)
{
  /* USER CODE BEGIN InitializeSystem */

	// TODO: Initialize additional hardware, e.g. micro_sd_card

	// TODO: Load calibration data

	osMutexAcquire(callibrationVariablesMutexHandle, osWaitForever);
	// TODO: Send calibration data to Sensors Reading and Filtering Task
	//Write
	//callibration_variables
	osMutexRelease(callibrationVariablesMutexHandle);

	// Set initial Jetson status
	jetson_status.on_off = OFF;
	jetson_status.connection = DISCONECTED;

	// Communicate to the Jetson that ARM is on
	HAL_GPIO_WritePin(JETSON_POWER_GPIO_Port, JETSON_POWER_Pin, 1);

	// Weak up the other tasks using an Event Flag
	osEventFlagsSet(wakeUpEventFlagHandle, WAKE_UP_EVENT_FLAG);

	// This tasks finalizes after system initialization
	vTaskDelete( NULL );

  /* USER CODE END InitializeSystem */
}

/* USER CODE BEGIN Header_ButtonsController */
/**
 * @brief Function implementing the ButtonsControllerTask thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_ButtonsController */
void ButtonsController(void *argument)
{
  /* USER CODE BEGIN ButtonsController */
	float fMaxSpeed = DEFAULT_SPEED, fLongitudinalSpeed, fRightSpeed, fLeftSpeed, fAbsAnalog_R_Y, fAbsAnalog_R_X, fLateral_Speed;
	char cOld_Bt_LB = 0, cOld_Bt_RB = 0;

	uint32_t threadFlags;

	// Wait for wakeUpEventFlag set by InitializeSystem task
	osEventFlagsWait(wakeUpEventFlagHandle, WAKE_UP_EVENT_FLAG, osFlagsNoClear, osWaitForever);

	HAL_UART_Receive_IT(&huart5, &ucRXBuff, 1);

	/* Infinite loop */
	for(;;)
	{
		// check if there is a new message from local interface
		threadFlags = osThreadFlagsWait(LOCAL_INTERFACE_EVENT, osFlagsWaitAny, TICKS_LOCAL_INTERFACE_WAIT_PERIOD);

		// Turn the buffer off
		HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, 0);

		// if the joystick has changed it status
		if(threadFlags == JOYSTICK_EVENT)
		{
			joystick_state.read = READ;

			HAL_GPIO_TogglePin(LD3_GPIO_Port, LD3_Pin);

			// CALCULATE THE MAXIMUM SPEED

			// If LB and RB are pressed together the speed is configured to DEFAULT_SPEED
			if(joystick_state.fBt_LB && joystick_state.fBt_RB)
			{
				fMaxSpeed = DEFAULT_SPEED;
			}
			// LB decrease the speed and RB increser the speed
			// The increment/decrement step is defined in SPEED_INCREMENT
			// The maximum and minimum speed is defined in MAXIMUM_SPEED and MINIMUM_SPEED
			else
			{
				// Check if RB was released
				if(!joystick_state.fBt_RB && cOld_Bt_RB == 1)
				{
					fMaxSpeed += SPEED_INCREMENT;
				}
				// Check if LB was released
				if(!joystick_state.fBt_LB && cOld_Bt_LB == 1)
				{
					fMaxSpeed -= SPEED_INCREMENT;
				}
				// Guarantee that the speed do not exceeds the maximum and minimum
				if(fMaxSpeed > MAXIMUM_SPEED)
					fMaxSpeed = MAXIMUM_SPEED;
				if(fMaxSpeed < MINIMUM_SPEED)
					fMaxSpeed = MINIMUM_SPEED;
			}
			// Store the old status of RB and LB to verify if the button was released in next iteration
			cOld_Bt_RB = joystick_state.fBt_RB;
			cOld_Bt_LB = joystick_state.fBt_LB;

			//CALCULATE EACH WHEEL SPEED

			// Get the position (modulus) of y axis of the right joystick (between -1 to 1)
			fAbsAnalog_R_Y = fabs(joystick_state.fAnalog_R_Y);
			// If the y position is outside the deadzone calculate the longitudinal speed
			if(fAbsAnalog_R_Y > DEAD_ZONE_JOYSTICK)
			{
				fAbsAnalog_R_Y = (fAbsAnalog_R_Y - DEAD_ZONE_JOYSTICK)/(1-DEAD_ZONE_JOYSTICK);
				if(joystick_state.fAnalog_R_Y > 0)
					fLongitudinalSpeed = fMaxSpeed * fAbsAnalog_R_Y;
				else
					fLongitudinalSpeed = fMaxSpeed * -fAbsAnalog_R_Y;
			}
			// If the y position is inside the deadzone the longitudinal speed is zero
			else
			{
				fLongitudinalSpeed = 0;
			}

			// Get the position (modulus) of x axis of the right joystick (between -1 to 1)
			fAbsAnalog_R_X = fabs(joystick_state.fAnalog_R_X);
			// If the x position is outside the deadzone calculate the lateral speed
			if(fAbsAnalog_R_X > DEAD_ZONE_JOYSTICK)
			{
				fAbsAnalog_R_X = (fAbsAnalog_R_X - DEAD_ZONE_JOYSTICK)/(1-DEAD_ZONE_JOYSTICK);
				// Calculate the lateral speed as function of the x axis of the joystick and longitudinal speed
				// If the longitudinal speed is zero, the lateral speed can reach the fMaxSpeed
				// If the longitudinal speed is maximum (1), the lateral speed is 0% of fMaxSpeed
				// If the longitudinal speed is between zero and maximum, the lateral speed is linearly interpolated
				fLateral_Speed = 1 * fAbsAnalog_R_X * fMaxSpeed * (1 - 0.8 * fAbsAnalog_R_Y);// * (1 - 1.1 * fAbsAnalog_R_Y);
				// Corrects the signal of the lateral speed
				if(joystick_state.fAnalog_R_X < 0)
					fLateral_Speed = -fLateral_Speed;
			}
			// If the x position is inside the deadzone the lateral speed is zero
			else
			{
				fLateral_Speed = 0;
			}

			// If LT is pressed the speed is zero for both wheels
			if(joystick_state.fBt_LT)
			{
				fLeftSpeed = 0;
				fRightSpeed = 0;
			}
			else
			{
				//if(fLongitudinalSpeed >= 0)
				//{
					fLeftSpeed = fLateral_Speed + fLongitudinalSpeed;//(1+0.6*fAbsAnalog_R_X)*fLongitudinalSpeed;
					fRightSpeed = -fLateral_Speed + fLongitudinalSpeed;//(1+0.6*fAbsAnalog_R_X)*fLongitudinalSpeed;
				/*}
				// If the robot os going backwards, the lateral speed reverses
				else
				{
					fLeftSpeed = -fLateral_Speed + fLongitudinalSpeed;
					fRightSpeed = fLateral_Speed + fLongitudinalSpeed;
				}*/
			}

			// Correct radius difference
			fLeftSpeed *= RIGHT_LEFT_WHEEL_PROPORTION;

			if(joystick_state.fBt_Y && joystick_state.fBt_B)
			{
				fLeftSpeed = (fMaxSpeed/DEFAULT_SPEED);
				fRightSpeed = 0;
			}
			else if(joystick_state.fBt_Y && joystick_state.fBt_X)
			{
				fLeftSpeed = 0;
				fRightSpeed = (fMaxSpeed/DEFAULT_SPEED);
			}
			else if(joystick_state.fBt_A && joystick_state.fBt_B)
			{
				fLeftSpeed = 0;
				fRightSpeed = -(fMaxSpeed/DEFAULT_SPEED);
			}
			else if(joystick_state.fBt_A && joystick_state.fBt_X)
			{
				fLeftSpeed = -(fMaxSpeed/DEFAULT_SPEED);
				fRightSpeed = 0;
			}
			else if(joystick_state.fBt_Y)
			{
				fLeftSpeed = (fMaxSpeed/DEFAULT_SPEED);
				fRightSpeed = (fMaxSpeed/DEFAULT_SPEED);
			}
			else if(joystick_state.fBt_A)
			{
				fLeftSpeed = -(fMaxSpeed/DEFAULT_SPEED);
				fRightSpeed = -(fMaxSpeed/DEFAULT_SPEED);
			}
			else if(joystick_state.fBt_B)
			{
				fLeftSpeed = (fMaxSpeed/DEFAULT_SPEED/2);
				fRightSpeed = -(fMaxSpeed/DEFAULT_SPEED/2);
			}
			else if(joystick_state.fBt_X)
			{
				fLeftSpeed = -(fMaxSpeed/DEFAULT_SPEED/2);
				fRightSpeed = (fMaxSpeed/DEFAULT_SPEED/2);
			}

			/*else if(joystick_state.fBt_UP && joystick_state.fBt_RIGHT)
			{
				fLeftSpeed = (fMaxSpeed/DEFAULT_SPEED);
				fRightSpeed = 0;
			}
			else if(joystick_state.fBt_UP && joystick_state.fBt_LEFT)
			{
				fLeftSpeed = 0;
				fRightSpeed = (fMaxSpeed/DEFAULT_SPEED);
			}
			else if(joystick_state.fBt_DOWN && joystick_state.fBt_RIGHT)
			{
				fLeftSpeed = 0;
				fRightSpeed = -(fMaxSpeed/DEFAULT_SPEED);
			}
			else if(joystick_state.fBt_DOWN && joystick_state.fBt_LEFT)
			{
				fLeftSpeed = -(fMaxSpeed/DEFAULT_SPEED);
				fRightSpeed = 0;
			}
			else if(joystick_state.fBt_UP)
			{
				fLeftSpeed = (fMaxSpeed/DEFAULT_SPEED);
				fRightSpeed = (fMaxSpeed/DEFAULT_SPEED);
			}
			else if(joystick_state.fBt_DOWN)
			{
				fLeftSpeed = -(fMaxSpeed/DEFAULT_SPEED);
				fRightSpeed = -(fMaxSpeed/DEFAULT_SPEED);
			}
			else if(joystick_state.fBt_RIGHT)
			{
				fLeftSpeed = (fMaxSpeed/DEFAULT_SPEED/2);
				fRightSpeed = -(fMaxSpeed/DEFAULT_SPEED/2);
			}
			else if(joystick_state.fBt_LEFT)
			{
				fLeftSpeed = -(fMaxSpeed/DEFAULT_SPEED/2);
				fRightSpeed = (fMaxSpeed/DEFAULT_SPEED/2);
			}*/




			local_cmd.read = NOT_READ;
			local_cmd.leftWheel = fLeftSpeed;
			local_cmd.rightWheel = fRightSpeed;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);
		}

		//TODO: implement state change
		//buttons_mode = FREE, LOCAL, ROS or CALIBATING

		// Send a ThreadFlag to System controller to signal that the mode has changed
		//osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_BUTTONS_MODE);
		if(threadFlags == IHM_EVENT)
		{
			HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, 1);
			ucNewCommand = 0;

			if(!strcmp((const char *)ucIHMReceivBuff, (const char *)"FT1"))//"N_ON_"))
			{
				local_cmd.read = NOT_READ;
				local_cmd.leftWheel = 1;
				local_cmd.rightWheel = 1;
				osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

			}
			else if(!strcmp((const char *)ucIHMReceivBuff, (const char *)"FT0"))//"N_OFF"))
			{
				local_cmd.read = NOT_READ;
				local_cmd.leftWheel = 0;
				local_cmd.rightWheel = 0;
				osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);
			}
			else if(!strcmp((const char *)ucIHMReceivBuff, (const char *)"BA1"))//"S_ON_"))
			{
				local_cmd.read = NOT_READ;
				local_cmd.leftWheel = -1;
				local_cmd.rightWheel = -1;
				osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

			}
			else if(!strcmp((const char *)ucIHMReceivBuff, (const char *)"BA0"))//"S_OFF"))
			{
				local_cmd.read = NOT_READ;
				local_cmd.leftWheel = 0;
				local_cmd.rightWheel = 0;
				osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);
			}
			else if(!strcmp((const char *)ucIHMReceivBuff, (const char *)"LE1"))//"W_ON_"))
			{
				local_cmd.read = NOT_READ;
				local_cmd.leftWheel = -0.5;
				local_cmd.rightWheel = 0.5;
				osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

			}
			else if(!strcmp((const char *)ucIHMReceivBuff, (const char *)"LE0"))//"W_OFF"))
			{
				local_cmd.read = NOT_READ;
				local_cmd.leftWheel = 0;
				local_cmd.rightWheel = 0;
				osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);
			}
			else if(!strcmp((const char *)ucIHMReceivBuff, (const char *)"RI1"))//"E_ON_"))
			{
				local_cmd.read = NOT_READ;
				local_cmd.leftWheel = 0.5;
				local_cmd.rightWheel = -0.5;
				osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

			}
			else if(!strcmp((const char *)ucIHMReceivBuff, (const char *)"RI0"))//"E_OFF"))
			{
				local_cmd.read = NOT_READ;
				local_cmd.leftWheel = 0;
				local_cmd.rightWheel = 0;
				osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);
			}
			else if(!strcmp((const char *)ucIHMReceivBuff, (const char *)"FL1"))//"NWON_"))
			{
				local_cmd.read = NOT_READ;
				local_cmd.leftWheel = 0;
				local_cmd.rightWheel = 1;
				osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

			}
			else if(!strcmp((const char *)ucIHMReceivBuff, (const char *)"FL0"))//"NWOFF"))
			{
				local_cmd.read = NOT_READ;
				local_cmd.leftWheel = 0;
				local_cmd.rightWheel = 0;
				osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);
			}
			else if(!strcmp((const char *)ucIHMReceivBuff, (const char *)"BL1"))//"SWON_"))
			{
				local_cmd.read = NOT_READ;
				local_cmd.leftWheel = 0;
				local_cmd.rightWheel = -1;
				osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

			}
			else if(!strcmp((const char *)ucIHMReceivBuff, (const char *)"BL0"))//"SWOFF"))
			{
				local_cmd.read = NOT_READ;
				local_cmd.leftWheel = 0;
				local_cmd.rightWheel = 0;
				osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);
			}
			else if(!strcmp((const char *)ucIHMReceivBuff, (const char *)"FR1"))//"NEON_"))
			{
				local_cmd.read = NOT_READ;
				local_cmd.leftWheel = 1;
				local_cmd.rightWheel = 0;
				osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

			}
			else if(!strcmp((const char *)ucIHMReceivBuff, (const char *)"FR0"))//"NEOFF"))
			{
				local_cmd.read = NOT_READ;
				local_cmd.leftWheel = 0;
				local_cmd.rightWheel = 0;
				osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);
			}
			else if(!strcmp((const char *)ucIHMReceivBuff, (const char *)"BR1"))//"SEON_"))
			{
				local_cmd.read = NOT_READ;
				local_cmd.leftWheel = -1;
				local_cmd.rightWheel = 0;
				osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);
			}
			else if(!strcmp((const char *)ucIHMReceivBuff, (const char *)"BR0"))//"SEOFF"))
			{
				local_cmd.read = NOT_READ;
				local_cmd.leftWheel = 0;
				local_cmd.rightWheel = 0;
				osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);
			}
			else if(!strcmp((const char *)ucIHMReceivBuff, (const char *)"STO"))
			{
				local_cmd.read = NOT_READ;
				local_cmd.leftWheel = 0;
				local_cmd.rightWheel = 0;
				osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);
			}
			else if(!strcmp((const char *)ucIHMReceivBuff, (const char *)"AUT"))
			{
				cMode = ROS;
				// Send a ThreadFlag to System controller to signal that the mode has changed
				osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_MODE);
			}
			else if(!strcmp((const char *)ucIHMReceivBuff, (const char *)"MAN"))
			{
				cMode = LOCAL;
				// Send a ThreadFlag to System controller to signal that the mode has changed
				osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_MODE);
			}
			else if(!strcmp((const char *)ucIHMReceivBuff, (const char *)"LIV"))
			{
				cMode = FREE;
				// Send a ThreadFlag to System controller to signal that the mode has changed
				osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_MODE);
			}
			else if(!strcmp((const char *)ucIHMReceivBuff, (const char *)"TRA"))
			{
				cMode = LOCKED;
				// Send a ThreadFlag to System controller to signal that the mode has changed
				osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_MODE);
			}
			else if(!strcmp((const char *)ucIHMReceivBuff, (const char *)"SE1")) // Emergency/secure on
			{
				EMERGENCY_ENABLE = 1;
				// Send a ThreadFlag to System controller to signal that the mode has changed
				osThreadFlagsSet(LcdAndLedControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_MODE);
			}
			else if(!strcmp((const char *)ucIHMReceivBuff, (const char *)"SE0")) // Emergency/secure off
			{
				EMERGENCY_ENABLE = 0;
				// Send a ThreadFlag to System controller to signal that the mode has changed
				osThreadFlagsSet(LcdAndLedControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_MODE);
			}
		}


		// Polling the buttons state
		if(HAL_GPIO_ReadPin(BT1_GPIO_Port, BT1_Pin))
		{
			HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, 1);
			cMode = LOCAL;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_MODE);
		}
		else if(HAL_GPIO_ReadPin(BT2_GPIO_Port, BT2_Pin))
		{
			HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, 1);
			cMode = ROS;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_MODE);
		}
		else if(HAL_GPIO_ReadPin(BT3_GPIO_Port, BT3_Pin))
		{
			HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, 1);
			cMode = FREE;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_MODE);
		}
		else if(HAL_GPIO_ReadPin(BT4_GPIO_Port, BT4_Pin))
		{
			HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, 1);
			cMode = LOCKED;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_MODE);
		}

		osDelay(MILISECONDS_TO_TICKS(20));

	}
  /* USER CODE END ButtonsController */
}

/* USER CODE BEGIN Header_LcdAndLedController */
/**
 * @brief Function implementing the LcdAndLedControllerTask thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_LcdAndLedController */
void LcdAndLedController(void *argument)
{
  /* USER CODE BEGIN LcdAndLedController */
	//unsigned char ucLCD0Msg[21], ucLCD1Msg[21], ucLCD2Msg[21], ucLCD3Msg[21];
	//uint32_t threadFlags;

	char lastMode = LOCAL;

	// Wait for wakeUpEventFlag set by InitializeSystem task
	osEventFlagsWait(wakeUpEventFlagHandle, WAKE_UP_EVENT_FLAG, osFlagsNoClear, osWaitForever);

	// Initialize the LCD
	//lcdInit(&hi2c3, (uint8_t)0x27, (uint8_t)4, (uint8_t)20);


	/* Infinite loop */
	for(;;)
	{
		unsigned char ucTemp[32];


		// controls the display update period (TICKS_LCD_LED_CONTROLLER_WAIT_PERIOD)
		osThreadFlagsWait(LCD_LED_CONTROLLER_FLAG_EVENT, osFlagsWaitAny, TICKS_LCD_LED_CONTROLLER_WAIT_PERIOD);

		if(cInitBat)
		{
			// Update battery charge on the IHM
			sprintf((char *)ucTemp, "j0.val=%d   ", (unsigned int)(battery_sctruct.dPercentage+0.5));
			unsigned char ucLen = strlen((char*)ucTemp);
			ucTemp[ucLen-3] = 0xFF;
			ucTemp[ucLen-2] = 0xFF;
			ucTemp[ucLen-1] = 0xFF;
			HAL_UART_Transmit(&huart5, ucTemp, ucLen,100);
		}

		// If the system is in ROS mode, turn on the red LED and Jetson Aux2
		if(system_mode_status.mode == ROS && lastMode !=ROS)
		{
			HAL_GPIO_WritePin(LD3_GPIO_Port , LD3_Pin, 1);
			HAL_GPIO_WritePin(IN_OUT_JETSON_ARM2_GPIO_Port, IN_OUT_JETSON_ARM2_Pin, 1);

			// Update the Mode on the IHM
			/*sprintf((char *)ucTemp, "j0.val=XX   ");
			unsigned char ucLen = strlen((char*)ucTemp);
			ucTemp[ucLen-3] = 0xFF;
			ucTemp[ucLen-2] = 0xFF;
			ucTemp[ucLen-1] = 0xFF;
			HAL_UART_Transmit_IT(&huart5, ucTemp, ucLen);*/

			sprintf((char *)ucTemp, "va2.txt=\"AUT\"   ");
			unsigned char ucLen = strlen((char*)ucTemp);
			ucTemp[ucLen-3] = 0xFF;
			ucTemp[ucLen-2] = 0xFF;
			ucTemp[ucLen-1] = 0xFF;
			HAL_UART_Transmit(&huart5, ucTemp, ucLen,100);

			lastMode = ROS;
		}
		else if(system_mode_status.mode != ROS && lastMode == ROS)
		{
			HAL_GPIO_WritePin(LD3_GPIO_Port , LD3_Pin, 0);
			HAL_GPIO_WritePin(IN_OUT_JETSON_ARM2_GPIO_Port, IN_OUT_JETSON_ARM2_Pin, 0);

			// Update the Mode on the IHM
			/* sprintf((char *)ucTemp, "j0.val=XX   ");
		  unsigned char ucLen = strlen((char*)ucTemp);
		  ucTemp[ucLen-3] = 0xFF;
		  ucTemp[ucLen-2] = 0xFF;
		  ucTemp[ucLen-1] = 0xFF;
		  HAL_UART_Transmit_IT(&huart5, ucTemp, ucLen);*/

			sprintf((char *)ucTemp, "va2.txt=\"MAN\"   ");
			unsigned char ucLen = strlen((char*)ucTemp);
			ucTemp[ucLen-3] = 0xFF;
			ucTemp[ucLen-2] = 0xFF;
			ucTemp[ucLen-1] = 0xFF;
			HAL_UART_Transmit(&huart5, ucTemp, ucLen,100);

			lastMode = LOCAL;
		}

		// If the system is in EMERGENCY, turn on the red LED and Jetson Aux1
		if(system_mode_status.emergency_status == EMERGENCY)
			HAL_GPIO_WritePin(IN_OUT_JETSON_ARM1_GPIO_Port, IN_OUT_JETSON_ARM1_Pin, 1);
		else
			HAL_GPIO_WritePin(IN_OUT_JETSON_ARM1_GPIO_Port, IN_OUT_JETSON_ARM1_Pin, 0);



		osDelay(200);


		/*osMutexAcquire(LCDDataMutexHandle, osWaitForever);
	  // TODO: Send message to the display and update the status LEDs and the buzzer
	  //Read and write:
	  //LCD_LED_buzzer_data.leds[0] //red
	  //LCD_LED_buzzer_data.leds[1] //yellow
	  //LCD_LED_buzzer_data.leds[2] //green
	  //LCD_LED_buzzer_data.buzzer
	  //LCD_LED_buzzer_data.msgDisplayLine1
	  //LCD_LED_buzzer_data.msgDisplayLine2
	  //LCD_LED_buzzer_data.msgDisplayLine3
	  //LCD_LED_buzzer_data.msgDisplayLine4

	  	 sprintf((char *)ucLCD0Msg, "Scooby Scobydooo !!!");
	  	 if(system_mode_status.mode == CONFIGURING)
	  		 sprintf((char *)ucLCD1Msg, "Mode: CONFIGURING");
	  	 else if(system_mode_status.mode == LOCAL)
	  		 sprintf((char *)ucLCD1Msg, "Mode: LOCAL");
	  	 else if(system_mode_status.mode == ROS)
	  		 sprintf((char *)ucLCD1Msg, "Mode: ROS");
	  	 else if(system_mode_status.mode == FREE)
	  		 sprintf((char *)ucLCD1Msg, "Mode: FREE");

	  	 if(system_mode_status.emergency_status == SAFE)
	  		 sprintf((char *)ucLCD2Msg, "Status: SAFE");
	  	 else if(system_mode_status.emergency_status == PRE_EMERGENCY)
	  		 sprintf((char *)ucLCD2Msg, "Status:PRE:%d", (system_mode_status.emergency_cause & PRE_EMERGENCY_MASK));
	  	 else if(system_mode_status.emergency_status == EMERGENCY)
	  		  sprintf((char *)ucLCD2Msg, "Status:EME:%d", (system_mode_status.emergency_cause & EMERGENCY_MASK));

	  	 sprintf((char *)ucLCD3Msg, "Battery: %3d %%", (unsigned int)battery_sctruct.dPercentage);

	  	  // Set cursor at zero position of line 0
	  	  lcdSetCursorPosition(0, 0);
	  	  // Print text at cursor position
	  	  lcdPrintStr((uint8_t*)ucLCD0Msg, strlen((char *)ucLCD0Msg));

	  	  // Set cursor at zero position of line 1
	  	  lcdSetCursorPosition(0, 1);
	  	  // Print text at cursor position
	  	  // Check if the display is with communication error
	  	  lcdPrintStr((uint8_t*)ucLCD1Msg, strlen((char *)ucLCD1Msg));

	  	  // Set cursor at zero position of line 2
	  	  lcdSetCursorPosition(0, 2);
	  	  // Print text at cursor position
	  	  // Check if the display is with communication error
	  	  lcdPrintStr((uint8_t*)ucLCD2Msg, strlen((char *)ucLCD2Msg));

	  	  // Set cursor at zero position of line 3
		  lcdSetCursorPosition(0, 3);
		  // Print text at cursor position
		  // Check if the display is with communication error
		  lcdPrintStr((uint8_t*)ucLCD3Msg, strlen((char *)ucLCD3Msg));
	  osMutexRelease(LCDDataMutexHandle);

	  osDelay(500);*/
	}
  /* USER CODE END LcdAndLedController */
}

/* USER CODE BEGIN Header_SystemController */
/**
 * @brief Function implementing the SystemControllerTask thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_SystemController */
void SystemController(void *argument)
{
  /* USER CODE BEGIN SystemController */


	// Temporary motors commands
	double motorLeftCmd, motorRightCmd;
	char cMotorCmd;

	char cEnteredInEmergency = 0; //,cOldMode = INIT_MODE;

	// thread flags which signalizes: new ROS command, new button command, new sensor data, and emergency.
	uint32_t threadFlags;

	// Init system mode and state
	system_mode_status.mode = CONFIGURING;
	system_mode_status.emergency_status = SAFE;
	system_mode_status.emergency_cause = NO_EMERGENCY;

	// Wait for wakeUpEventFlag set by InitializeSystem task
	osEventFlagsWait(wakeUpEventFlagHandle, WAKE_UP_EVENT_FLAG, osFlagsNoClear, osWaitForever);

	// After configuration, the system starts in the mode ROS
	system_mode_status.mode = INIT_MODE;

	/* Infinite loop */
	for(;;)
	{

		// Wait for thread flags (the thread flags are defined in main.h)
		if(system_mode_status.mode == LOCAL)
			threadFlags = osThreadFlagsWait(SYSTEM_CONTROLLER_FLAG_ALL, osFlagsWaitAny, 50);
		else
			threadFlags = osThreadFlagsWait(SYSTEM_CONTROLLER_FLAG_ALL, osFlagsWaitAny, TICKS_SYSTEM_CONTROLLER_TIMEOUT);


		//If a button was pressed verify if MODE changed
		if (threadFlags == SYSTEM_CONTROLLER_FLAG_MODE)
		{
			//Check if the mode changed
			if(cMode == ROS)
			{
				if(system_mode_status.emergency_status != EMERGENCY)
				{
					system_mode_status.mode = ROS;

					osThreadSuspend(JoystickHandle);

					// Send a ThreadFlag to System controller to sinalize that a new ROS command is available
					osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_ROS_CMD);

					/*ROS_cmd.read = NOT_READ;
				ROS_cmd.leftWheel = 0;
				ROS_cmd.rightWheel = 0;*/
				}
				else
				{
					system_mode_status.mode = LOCAL;

					osThreadResume(JoystickHandle);

					/*local_cmd.read = NOT_READ;
				local_cmd.leftWheel = 0;
				local_cmd.rightWheel = 0;*/
				}
			}
			else if(cMode == LOCAL)
			{
				system_mode_status.mode = LOCAL;

				osThreadResume(JoystickHandle);

				/*local_cmd.read = NOT_READ;
			local_cmd.leftWheel = 0;
			local_cmd.rightWheel = 0;*/
			}
			else if(cMode == FREE)
			{
				system_mode_status.mode = FREE;

				/*local_cmd.read = NOT_READ;
			local_cmd.leftWheel = 0;
			local_cmd.rightWheel = 0;*/
			}
			else if(cMode == LOCKED)
			{
				system_mode_status.mode = LOCKED;

				//local_cmd.read = NOT_READ;

			}
			else if(cMode == CALIBRATING)
			{
				system_mode_status.mode = CALIBRATING;

				//local_cmd.read = NOT_READ;
			}

			ROS_cmd.read = NOT_READ;
			ROS_cmd.leftWheel = 0;
			ROS_cmd.rightWheel = 0;

			local_cmd.read = NOT_READ;
			local_cmd.leftWheel = 0;
			local_cmd.rightWheel = 0;
		}

		// Check if it occurs a timeout
		if (threadFlags == SYSTEM_CONTROLLER_FLAG_TIMEOUT)
		{
			// set the emergency timeout cause
			system_mode_status.emergency_cause |= COMMUNICATION_TIMEOUT;

			// Stop the motors speed to zero if lost connection to Jetson (ROS mode)
			// or when do not receive local commands (LOCAL mode)
			ROS_cmd.read = NOT_READ;
			ROS_cmd.leftWheel = 0;
			ROS_cmd.rightWheel = 0;

			// Send a ThreadFlag to System controller to sinalize that a new ROS command is available
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_ROS_CMD);
		}
		else
		{
			// clean the emergency timeout cause
			system_mode_status.emergency_cause &= ~COMMUNICATION_TIMEOUT;
		}

		// Check if the system is entering or exiting the state of EMERGENCY
		if (threadFlags == SYSTEM_CONTROLLER_FLAG_EMERGENCY)
		{
			//Make sure that the emergency sensors were not processed before
			if(emergency_sensors.read == NOT_READ)
			{
				emergency_sensors.read = READ;

				// Register/clean the emergency causes
				if(emergency_sensors.stopButton)
					system_mode_status.emergency_cause |= STOP_BUTTON;
				else
					system_mode_status.emergency_cause &= ~STOP_BUTTON;

				if(emergency_sensors.bumper)
					system_mode_status.emergency_cause |= BUMPER;
				else
					system_mode_status.emergency_cause &= ~BUMPER;

				/*if(emergency_sensors.floorSensor)
				system_mode_status.emergency_cause |= FLOOR;
			else
				system_mode_status.emergency_cause &= ~FLOOR;*/

				if(emergency_sensors.temperature[0])
					system_mode_status.emergency_cause |= OVERHEAT_BATTERY;
				else
					system_mode_status.emergency_cause &= ~OVERHEAT_BATTERY;

				if(emergency_sensors.temperature[1])
					system_mode_status.emergency_cause |= OVERHEAT_LEFT_MOTOR;
				else
					system_mode_status.emergency_cause &= ~OVERHEAT_LEFT_MOTOR;

				if(emergency_sensors.temperature[2])
					system_mode_status.emergency_cause |= OVERHEAT_RIGHT_MOTOR;
				else
					system_mode_status.emergency_cause &= ~OVERHEAT_RIGHT_MOTOR;

				if(emergency_sensors.motorsOvercurrent[0])
					system_mode_status.emergency_cause |= OVERCURRENT_LEFT_MOTOR;
				else
					system_mode_status.emergency_cause &= ~OVERCURRENT_LEFT_MOTOR;

				if(emergency_sensors.motorsOvercurrent[1])
					system_mode_status.emergency_cause |= OVERCURRENT_RIGHT_MOTOR;
				else
					system_mode_status.emergency_cause &= ~OVERCURRENT_RIGHT_MOTOR;
			}
		}

		// Check if it is set any emergency, if yes, put the system in EMERGENCY status
		if(system_mode_status.emergency_cause & EMERGENCY_MASK)
		{
			// When it enter in emergency for the first time, register the current MODE
			if(cEnteredInEmergency == 0)
			{
				//cOldMode = system_mode_status.mode;
				cEnteredInEmergency = 1;

				//Stop motors immediately
				/*motor_cmd.read = NOT_READ;
			motor_cmd.cmd = STOP_CMD;
			motor_cmd.leftWheel = 0;
			motor_cmd.rightWheel = 0;

			// Send a ThreadFlag to Motors Controller to signal that a new motor command available
			osThreadFlagsSet(MotorControllerTaskHandle, MOTOR_CONTROLLER_NEW_COMMAND);*/
			}

			// Update the system state
			system_mode_status.emergency_status = EMERGENCY;

			if(system_mode_status.mode == ROS)
				system_mode_status.mode = FREE;

			//Change the mode to LOCAL
			//cMode = LOCAL;//cMode = LOCAL;
			// Send a ThreadFlag to System controller to signal that the mode has changed
			//osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_MODE);

		}
		else
		{
			system_mode_status.emergency_status = SAFE;

			// When it went back from emergency for the first time, recover the old mode
			if(cEnteredInEmergency == 1)
			{
				//system_mode_status.mode = cOldMode;
				cEnteredInEmergency = 0;

				//Stop motors immediately
				/*motor_cmd.read = NOT_READ;
			motor_cmd.cmd = RUN_CMD;
			motor_cmd.leftWheel = 0;
			motor_cmd.rightWheel = 0;

			// Send a ThreadFlag to Motors Controller to signal that a new motor command available
			osThreadFlagsSet(MotorControllerTaskHandle, MOTOR_CONTROLLER_NEW_COMMAND);*/


				/*ROS_cmd.read = NOT_READ;
			ROS_cmd.leftWheel = 0;
			ROS_cmd.rightWheel = 0;

			// Send a ThreadFlag to System controller to sinalize that a new ROS command is available
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_ROS_CMD);

			local_cmd.read = NOT_READ;
			local_cmd.leftWheel = 0;
			local_cmd.rightWheel = 0;*/
			}
		}


		// Check if the system will enter or leave in PRE_EMERCY Mode due ultrassound obstacle identification
		// Check if ultrassonics are being updated
		//Acquire the mutex
		osMutexAcquire(ultrassonicMutexHandle, osWaitForever);

		if(ultrassonic_sensors_struct.ultrassonicSensors[0] < ULTRASSOUND_THRESHOLD)
			system_mode_status.emergency_cause |= ULTRASSOUND_FRONT;
		else
			system_mode_status.emergency_cause &= ~ULTRASSOUND_FRONT;

		if(ultrassonic_sensors_struct.ultrassonicSensors[1] < ULTRASSOUND_THRESHOLD)
			system_mode_status.emergency_cause |= ULTRASSOUND_LEFT;
		else
			system_mode_status.emergency_cause &= ~ULTRASSOUND_LEFT;

		if(ultrassonic_sensors_struct.ultrassonicSensors[2] < ULTRASSOUND_THRESHOLD)
			system_mode_status.emergency_cause |= ULTRASSOUND_RIGHT;
		else
			system_mode_status.emergency_cause &= ~ULTRASSOUND_RIGHT;

		if(ultrassonic_sensors_struct.ultrassonicSensors[3] < ULTRASSOUND_THRESHOLD)
			system_mode_status.emergency_cause |= ULTRASSOUND_BACK;
		else
			system_mode_status.emergency_cause &= ~ULTRASSOUND_BACK;

		// Release mutex
		osMutexRelease(ultrassonicMutexHandle);

		// Check if the system will enter in pre emergency mode due laser obtacle identification
		// Check if lasers are being updated
		osMutexAcquire(laserMutexHandle, osWaitForever);

		if(laser_sensors_struct.laserSensors[0] < LASER_THRESHOLD)
			system_mode_status.emergency_cause |= LASER_FRONT_LEFT;
		else
			system_mode_status.emergency_cause &= ~LASER_FRONT_LEFT;

		if(laser_sensors_struct.laserSensors[1] < LASER_THRESHOLD)
			system_mode_status.emergency_cause |= LASER_FRONT_RIGHT;
		else
			system_mode_status.emergency_cause &= ~LASER_FRONT_RIGHT;

		if(laser_sensors_struct.laserSensors[2] < LASER_THRESHOLD)
			system_mode_status.emergency_cause |= LASER_LEFT_LEFT;
		else
			system_mode_status.emergency_cause &= ~LASER_LEFT_LEFT;

		if(laser_sensors_struct.laserSensors[3] < LASER_THRESHOLD)
			system_mode_status.emergency_cause |= LASER_LEFT_RIGHT;
		else
			system_mode_status.emergency_cause &= ~LASER_LEFT_RIGHT;

		if(laser_sensors_struct.laserSensors[4] < LASER_THRESHOLD)
			system_mode_status.emergency_cause |= LASER_RIGHT_LEFT;
		else
			system_mode_status.emergency_cause &= ~LASER_RIGHT_LEFT;

		if(laser_sensors_struct.laserSensors[5] < LASER_THRESHOLD)
			system_mode_status.emergency_cause |= LASER_RIGHT_LEFT;
		else
			system_mode_status.emergency_cause &= ~LASER_RIGHT_LEFT;

		if(laser_sensors_struct.laserSensors[6] < LASER_THRESHOLD)
			system_mode_status.emergency_cause |= LASER_BACK_LEFT;
		else
			system_mode_status.emergency_cause &= ~LASER_BACK_LEFT;

		if(laser_sensors_struct.laserSensors[7] < LASER_THRESHOLD)
			system_mode_status.emergency_cause |= LASER_BACK_RIGHT;
		else
			system_mode_status.emergency_cause &= ~LASER_BACK_RIGHT;

		// Release mutex
		osMutexRelease(laserMutexHandle);

		// If the system is not in EMERGENCY put the system in SAFE or PRE_EMERGECY Mode
		if(system_mode_status.emergency_status != EMERGENCY)
		{
			if(system_mode_status.emergency_cause & PRE_EMERGENCY_MASK)
				system_mode_status.emergency_status = PRE_EMERGENCY;
			else
				system_mode_status.emergency_status = SAFE;
		}

		// If the system in EMERGENCY status and EMERGENCY is enabled, stops the motors
		if((system_mode_status.emergency_status == EMERGENCY) && EMERGENCY_ENABLE)
		{
			//Stop motors immediately
			cMotorCmd = STOP_CMD;
			motorLeftCmd = 0;
			motorRightCmd = 0;

			// Send a ThreadFlag to Motors Controller to signal that a new motor command available
			osThreadFlagsSet(MotorControllerTaskHandle, MOTOR_CONTROLLER_NEW_COMMAND);
		}
		// The system is not in emergency or EMERGENCY is disabled
		// Since the system is NOT in EMERGENCY status get the motors commands from ROS or LOCAL, FREE or CALIBRATION
		//Get the ROS commands,
		else if (system_mode_status.mode == ROS)
		{
			//Check if there is a new command from ROS
			if(threadFlags == SYSTEM_CONTROLLER_FLAG_ROS_CMD)
			{
				//Make sure this message was not processed before
				if(ROS_cmd.read == NOT_READ)
				{
					ROS_cmd.read = READ;
					cMotorCmd = RUN_CMD;
					motorLeftCmd = ROS_cmd.leftWheel;
					motorRightCmd = ROS_cmd.rightWheel;
				}
			}
		}
		//Get the LOCAL commands,
		else if (system_mode_status.mode == LOCAL)
		{
			//Check if there is a new command from buttons
			//if(threadFlags == SYSTEM_CONTROLLER_FLAG_JOYSTICK_CMD)
			//{
			//Make sure this message was not processed before
			if(local_cmd.read == NOT_READ)
			{
				local_cmd.read = READ;
				cMotorCmd = RUN_CMD;
				motorLeftCmd = local_cmd.leftWheel;
				motorRightCmd = local_cmd.rightWheel;
			}
			//}
		}
		// Gets the callibration commands
		else if (system_mode_status.mode == CALIBRATING)
		{
			//TODO: get the command from calibration functions (to be implemented in a state machine)

			//motorLeftCmd = ????;
			//motorRightCmd = ????;
		}
		// Left the motors free
		else if (system_mode_status.mode == FREE)
		{
			//Make sure this message was not processed before
			if(local_cmd.read == NOT_READ)
			{
				local_cmd.read = READ;
				motorLeftCmd = local_cmd.leftWheel;
				motorRightCmd = local_cmd.rightWheel;
				if((motorLeftCmd  == 0)  && (motorRightCmd == 0))
					cMotorCmd = FREE_CMD;
				else
					cMotorCmd = RUN_CMD;

			}
		}
		else if (system_mode_status.mode == LOCKED)
		{
			//Make sure this message was not processed before
			if(local_cmd.read == NOT_READ)
			{
				local_cmd.read = READ;
				cMotorCmd = RUN_CMD;//STOP_CMD;
				motorLeftCmd = 0;
				motorRightCmd = 0;
			}
		}


		//Send the command to the Motors
		motor_cmd.read = NOT_READ;
		motor_cmd.cmd = cMotorCmd;
		motor_cmd.leftWheel = motorLeftCmd;
		motor_cmd.rightWheel = motorRightCmd;

		// Send a ThreadFlag to Motors Controller to signal that a new motor command available
		osThreadFlagsSet(MotorControllerTaskHandle, MOTOR_CONTROLLER_NEW_COMMAND);



		osMutexAcquire(statusMutexHandle, osWaitForever);
		// TODO: update the global status
		osMutexRelease(statusMutexHandle);

		// TODO: send the mode and emergency status info to the LED, LCD, and buzzer

		osMutexAcquire(LCDDataMutexHandle, osWaitForever);
		//TODO: send the mode, emergency status an battery level info to the LED, LCD, and buzzer
		//Write:
		//LCD_LED_buzzer_data.leds[0] //red
		//LCD_LED_buzzer_data.leds[1] //yellow
		//LCD_LED_buzzer_data.leds[2] //green
		//LCD_LED_buzzer_data.buzzer
		//LCD_LED_buzzer_data.msgDisplayLine1
		//LCD_LED_buzzer_data.msgDisplayLine2
		//LCD_LED_buzzer_data.msgDisplayLine3
		//LCD_LED_buzzer_data.msgDisplayLine4
		osMutexRelease(LCDDataMutexHandle);

	}
  /* USER CODE END SystemController */
}

/* USER CODE BEGIN Header_MotorController */
/**
 * @brief Function implementing the MotorControllerTask thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_MotorController */
void MotorController(void *argument)
{
  /* USER CODE BEGIN MotorController */
	// Stores the thread flags
	uint32_t threadFlags;

	unsigned int uiMotorHisteresys = 0;

	// Wait for wakeUpEventFlag set by InitializeSystem task
	osEventFlagsWait(wakeUpEventFlagHandle, WAKE_UP_EVENT_FLAG, osFlagsNoClear, osWaitForever);

	// Enable motors voltage
	HAL_GPIO_WritePin(ARM_ENABLE_M1_GPIO_Port,ARM_ENABLE_M1_Pin,1);//Acione Rele 01 do motor 01
	osDelay(500);// aguarde 500 ms para acionamento do motor 02 "Evitar picos de corrente simultanea"
	HAL_GPIO_WritePin(ARM_ENABLE_M2_GPIO_Port,ARM_ENABLE_M2_Pin,1);// Acione o Rele 02 do motor 02
	osDelay(500);// Aguarde 500 ms para estabilização da tensão no motor 02

	// Initialize the motors communication
	motorsInit (&huart6, &huart1, &hdac1,
			MOTOR1_EN_GPIO_Port, MOTOR1_EN_Pin, MOTOR1_DIR_GPIO_Port, MOTOR1_DIR_Pin,
			MOTOR2_EN_GPIO_Port, MOTOR2_EN_Pin, MOTOR2_DIR_GPIO_Port, MOTOR2_DIR_Pin);

	/* Infinite loop */
	for(;;)
	{
		// Wait for a motor command for 5*PUBLISHER_PERIOD_MS
		threadFlags = osThreadFlagsWait(MOTOR_CONTROLLER_NEW_COMMAND, osFlagsWaitAny, TICKS_MOTORS_COMMAND_TIMEOUT);

		// If a command is received before timeout send this command to the motors
		if(threadFlags == MOTOR_CONTROLLER_NEW_COMMAND)
		{
			if(motor_cmd.leftWheel==0 && motor_cmd.rightWheel==0)
			{
				if(++uiMotorHisteresys > MOTOR_MUSIC_HISTERESYS_TIEMOUT)
				{
					uiMotorHisteresys = 0;
					HAL_GPIO_WritePin(RELE_AUX_1_GPIO_Port, RELE_AUX_1_Pin, 0);
				}
			}
			else
			{
				//if(system_mode_status.mode == ROS)
				{
				    uiMotorHisteresys = 0;
					HAL_GPIO_WritePin(RELE_AUX_1_GPIO_Port, RELE_AUX_1_Pin, 1);
				}
			}


			motor_cmd.read = READ;
			motorsControl(motor_cmd.leftWheel, motor_cmd.rightWheel, motor_cmd.cmd);
		}
		// If a command is not received before timeout stop the motors immediately
		else if(threadFlags == MOTOR_CONTROLLER_FLAG_TIMEOUT)
		{
			//HAL_GPIO_WritePin(RELE_AUX_1_GPIO_Port, RELE_AUX_1_Pin, 0);

			motorsControl(0, 0, STOP_CMD);
		}
		// If an unknown error occurs
		else
		{
			printf("Error putting cmd_vel in the queue (line %d)\n", __LINE__);
			Error_Handler();
		}


	}
  /* USER CODE END MotorController */
}

/* USER CODE BEGIN Header_SensorsReading */
/**
 * @brief Function implementing the SensorsReadingTask thread.
 * @param argument: Not used
 * @retval None
 */
/* USER CODE END Header_SensorsReading */
void SensorsReading(void *argument)
{
  /* USER CODE BEGIN SensorsReading */

	encoderStruct temp_encoder_data;
	//uint8_int16_union ui8Ui16Aux;
	//unsigned char ucCount;

	HAL_GPIO_WritePin(IN_OUT_JETSON_ARM2_GPIO_Port, IN_OUT_JETSON_ARM2_Pin, 1);


	// Wait for wakeUpEventFlag set by InitializeSystem task
	osEventFlagsWait(wakeUpEventFlagHandle, WAKE_UP_EVENT_FLAG, osFlagsNoClear, osWaitForever);


	// TODO: Initialize sensors

	//Initializing analog sensors: 4x ultrassonic, Battery Voltage and Battery Current
	//Calibrating ADCs
	if (HAL_ADCEx_Calibration_Start(&hadc1,ADC_CALIB_OFFSET_LINEARITY, ADC_SINGLE_ENDED) != HAL_OK)
	{
		/* Calibration Error */
		Error_Handler();
	}
	if (HAL_ADCEx_Calibration_Start(&hadc2,ADC_CALIB_OFFSET_LINEARITY, ADC_SINGLE_ENDED) != HAL_OK)
	{
		/* Calibration Error */
		Error_Handler();
	}
	if (HAL_ADCEx_Calibration_Start(&hadc3,ADC_CALIB_OFFSET_LINEARITY, ADC_SINGLE_ENDED) != HAL_OK)
	{
		/* Calibration Error */
		Error_Handler();
	}
	// Starting ADCs in DMA mode (the conversion results are stored automatically in sADC1, sADC2 e sADC3)
	if(HAL_ADC_Start_DMA(&hadc1, (uint32_t *)sADC1, 5)!= HAL_OK)
	{
		Error_Handler();
	}
	if(HAL_ADC_Start_DMA(&hadc2, (uint32_t *)sADC2, 4)!= HAL_OK)
	{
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

	//Initializing I2C sensors: 8x mini lidar, 12x INA219(voltage and current), 4x LM75 (temperature)

	// 8x mini lidar i2c 2
	//Code to discover the mini-lidar ID
	/*unsigned char id[2];
  lidar_reset(&hi2c2, LIDAR_DEFAULT_ADDR);
  lidar_getI2CID(id);*/

	// Reset all mini lidars
	lidar_reset(&hi2c2, LIDAR_DEFAULT_ADDR);
	// Initialize all mini lidars in Mode 7
	// Mode 7: Low speed, VERY low sensitivity detection, low erroneous measurements
	lidar_init(&hi2c2, 7, LIDAR_DEFAULT_ADDR);
	// Set an specific addres to each mini lidar
	// The number of mini-lidars is defined in the file, LIDAR-Lite_v3_.h, in the variable NUMBER_LIDAR_LITE
	// The addresses of mini lidares are defined in the file, LIDAR-Lite_v3_.c, in the variable LIDAR_LITE_UNIT_ID
	lidar_setI2Caddr_all(0);

	// 12x INA219 (voltage and current)
	//INA219Init (&hi2c1);

	// 4x LM75 (temperature)
	//LM75Init (&hi2c3);

	//Initializing SPI sensor: IMU Analog Devices
	// TODO:

	// start encoder timers
	HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
	HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);

	// Start timer used by wheel speed calculation
	HAL_TIM_Base_Start(&htim2);

	// Start the periodic timer of 20 ms which activate the periodic tasks (Sensors Reading) with interrupts
	//HAL_TIM_Base_Start_IT(&htim7);
	// Software timer option
	osTimerStart(sensorAcquistionTimerHandle, SENSORS_TIMER_PERIOD);

	/* Infinite loop */
	for(;;)
	{
		// Wait for the timer to send a periodic event flag (period defined by PUBLISHER_PERIOD_MS)
		osThreadFlagsWait(SENSORS_READING_TIMER_INTERRUPT, osFlagsWaitAny, osWaitForever);

		// TEST: change mode when the button is pressed
		/*if(HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin))
	{
		HAL_GPIO_TogglePin(IN_OUT_JETSON_ARM2_GPIO_Port, IN_OUT_JETSON_ARM2_Pin);
		HAL_GPIO_TogglePin(LD3_GPIO_Port, LD3_Pin);
	}*/

		// Blink the LED2 (orange) for debugging
		//HAL_GPIO_TogglePin(LD2_GPIO_Port , LD2_Pin);

		// Get distances from mini-lidars
		lidar_distance_all(1, iDists);
		// Check if encoders are being used by systemController or sensorsReading tasks
		osMutexAcquire(laserMutexHandle, osWaitForever);
		laser_sensors_struct.sent = NO;
		laser_sensors_struct.laserSensors[0] = ((float)iDists[0]/100); //range_front_left_msg
		laser_sensors_struct.laserSensors[1] = ((float)iDists[1]/100); //range_front_right_msg
		laser_sensors_struct.laserSensors[2] = ((float)iDists[2]/100); //range_left_left_msg
		laser_sensors_struct.laserSensors[3] = ((float)iDists[3]/100); //range_left_right_msg
		laser_sensors_struct.laserSensors[4] = ((float)iDists[4]/100); //range_right_left_msg
		laser_sensors_struct.laserSensors[5] = ((float)iDists[5]/100); //range_right_right_msg
		laser_sensors_struct.laserSensors[6] = ((float)iDists[6]/100); //range_back_left_msg
		laser_sensors_struct.laserSensors[7] = ((float)iDists[7]/100); //range_back_right_msg
		// Release the mutex
		osMutexRelease(laserMutexHandle);


		// Get encoders readings
		motorsReadEncoder (&temp_encoder_data);
		// Check if encoders are being used by systemController or sensorsReading tasks
		osMutexAcquire(encoderMutexHandle, osWaitForever);
		encoder_struct.sent = NO;
		encoder_struct.positionLeft = temp_encoder_data.positionLeft;
		encoder_struct.positionRight = temp_encoder_data.positionRight;
		encoder_struct.velocityLeft = temp_encoder_data.velocityLeft;
		encoder_struct.velocityRight = temp_encoder_data.velocityRight;
		// Release the mutex
		osMutexRelease(encoderMutexHandle);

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

	// Check if temperature is being sent
	// Acquire the mutex
	osMutexAcquire(temperatureMutexHandle, osWaitForever);
		temp_sensors_struct.sent = NO;
		temp_sensors_struct.tempAir = fTemperatures[0];
		temp_sensors_struct.tempBattery = fTemperatures[1];
		temp_sensors_struct.tempLeftMotor = fTemperatures[2];
		temp_sensors_struct.tempRightMotor = fTemperatures[3];
	osMutexRelease(temperatureMutexHandle);*/

		//Read analog sensors (stored in sADCX[] by DMA)
		// Check if ultrassonic sensors are being sent
		// Acquire the mutex
		osMutexAcquire(ultrassonicMutexHandle, osWaitForever);
		ultrassonic_sensors_struct.sent = NO;
		ultrassonic_sensors_struct.ultrassonicSensors[0] = (sADC1[0]*ULTRASSONIC_ANGULAR_COEF + ULTRASSONIC_LINEAR_COEF)/100;
		ultrassonic_sensors_struct.ultrassonicSensors[1] = (sADC2[0]*ULTRASSONIC_ANGULAR_COEF + ULTRASSONIC_LINEAR_COEF)/100;
		ultrassonic_sensors_struct.ultrassonicSensors[2] = (sADC3[0]*ULTRASSONIC_ANGULAR_COEF + ULTRASSONIC_LINEAR_COEF)/100;
		ultrassonic_sensors_struct.ultrassonicSensors[3] = (sADC1[1]*ULTRASSONIC_ANGULAR_COEF + ULTRASSONIC_LINEAR_COEF)/100;
		osMutexRelease(ultrassonicMutexHandle);

		// Read motors current
		//motors_current.sent = NO;
		//motors_current.dleftMotor = sADC1[4]*MOTOR_CURRENT_ANGULAR_COEF + MOTOR_CURRENT_LINEAR_COEF;
		//motors_current.drightMotor = sADC3[4]*MOTOR_CURRENT_ANGULAR_COEF + MOTOR_CURRENT_LINEAR_COEF;

		temp_sensors_struct.sent = NO;
		TEST_LEFT_MOTOR_CURRENT = sADC1[4]*MOTOR_CURRENT_ANGULAR_COEF + MOTOR_CURRENT_LINEAR_COEF;
		TEST_RIGHT_MOTOR_CURRENT = sADC3[4]*MOTOR_CURRENT_ANGULAR_COEF + MOTOR_CURRENT_LINEAR_COEF;


		// Averaging battery samples
		dVolAvg += sADC2[1];
		dCurAvg += sADC3[1];
		uiContAvg++;

		// Averaging battery voltage when the vehicle is stopped
		if(cInitBat == 0 || (encoder_struct.velocityLeft==0 && encoder_struct.velocityRight==0 && motor_cmd.leftWheel==0 && motor_cmd.rightWheel==0))
		{
			dVolAvgStopped += sADC2[1];
			uiContAvgStopped++;
		}

		if(uiContAvg >= BATTERY_UPDATE_PERIOD_IN_SAMPLES || cInitBat == 0)
		{
			cInitBat = 1;
			// Calculate the averages
			dVolAvg /= uiContAvg;
			dCurAvg /= uiContAvg;

			osMutexAcquire(batteryStatusMutexHandle, osWaitForever);
			battery_sctruct.sent = NO;
			battery_sctruct.dVoltage = dVolAvg*BATTERY_VOLTAGE_ANGULAR_COEF + BATTERY_VOLTAGE_LINEAR_COEF;
			battery_sctruct.dCurrent = dCurAvg*BATTERY_CURRENT_ANGULAR_COEF + BATTERY_CURRENT_LINEAR_COEF;
			// Check if there was any voltage sample of when the vehicle was stopped (uiContAvgStopped != 0)
			if(uiContAvgStopped)
			{
				// Calculate the battery voltage when stoped
				dVolAvgStopped = (dVolAvgStopped/uiContAvgStopped)*BATTERY_VOLTAGE_ANGULAR_COEF + BATTERY_VOLTAGE_LINEAR_COEF;
				// Estimate the battery charge based on battery when vehicle is stopped
				battery_sctruct.dPercentage = (100 * (dVolAvgStopped-BATTERY_MIN_VOLTAGE)) / (BATTERY_MAX_VOLTAGE - BATTERY_MIN_VOLTAGE);
				if(battery_sctruct.dPercentage > 100)
					battery_sctruct.dPercentage = 100;
				if(battery_sctruct.dPercentage < 0)
					battery_sctruct.dPercentage = 0;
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
		if(uiJetsonConnectionCount++ > JETSON_CONNECTION_TIMEOUT_COUNTS)
		{
			if(ucJetsonConnectedFlag)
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

		// TODO: Reading the other sensors and uptate the sensors scructs using the mutexes

	}
  /* USER CODE END SensorsReading */
}

/* USER CODE BEGIN Header_StartJoystick */
/**
* @brief Function implementing the Joystick thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartJoystick */
void StartJoystick(void *argument)
{
  /* USER CODE BEGIN StartJoystick */

  /* init code for USB_HOST */
  MX_USB_HOST_Init();

  /*Power up the USB */
  HAL_GPIO_WritePin(USB_JOYSTICK_EN_GPIO_Port, USB_JOYSTICK_EN_Pin, 1);

  /* Infinite loop */
  for(;;)
  {

	if(USBH_HID_GetDeviceType(&hUsbHostFS) == HID_JOYSTICK)
	{
		// se chegou um novo dado
		if( USBH_HID_GetJoyInfo(&hUsbHostFS) != NULL)
		{
			// Configure the analog readings between -1 and 1
			joystick_state.fAnalog_R_X = (joy_info.R_X-JOY_R_X_INIT)*0.0078125;
			joystick_state.fAnalog_R_Y = (joy_info.R_Y-JOY_R_Y_INIT)*-0.0078125;

			joystick_state.fBt_RB = (joy_info.Buttons_2 & BUTTONS2_RB) ? 1 : 0;
			joystick_state.fBt_LB = (joy_info.Buttons_2 & BUTTONS2_LB) ? 1 : 0;
			joystick_state.fBt_RT = (joy_info.Buttons_2 & BUTTONS2_RT) ? 1 : 0;
			joystick_state.fBt_LT = (joy_info.Buttons_2 & BUTTONS2_LT) ? 1 : 0;

			joystick_state.fBt_A = (joy_info.Buttons_1 & BUTTONS1_A) ? 1 : 0;
			joystick_state.fBt_B = (joy_info.Buttons_1 & BUTTONS1_B) ? 1 : 0;
			joystick_state.fBt_X = (joy_info.Buttons_1 & BUTTONS1_X) ? 1 : 0;
			joystick_state.fBt_Y = (joy_info.Buttons_1 & BUTTONS1_Y) ? 1 : 0;

			/*joystick_state.fBt_UP = (joy_info.Buttons_1 & BUTTONS1_UP) ? 1 : 0;
			joystick_state.fBt_DOWN = (joy_info.Buttons_1 & BUTTONS1_DOWN) ? 1 : 0;
			joystick_state.fBt_LEFT = (joy_info.Buttons_1 & BUTTONS1_LEFT) ? 1 : 0;
			joystick_state.fBt_RIGHT = (joy_info.Buttons_1 & BUTTONS1_RIGHT) ? 1 : 0;*/

			joystick_state.read = NOT_READ;

			// Send a ThreadFlag to Buttons Controller to signal that the joystick state has changed
			osThreadFlagsSet(ButtonsControllerTaskHandle, JOYSTICK_EVENT);
		}
	}
	else
	{
		// reset the USB once
		HAL_GPIO_WritePin(USB_OTG_FS_PWR_EN_GPIO_Port, USB_OTG_FS_PWR_EN_Pin, 0);
		//HAL_UART_Receive_IT(&huart5, &ucRXBuff, 1);
		osDelay(MILISECONDS_TO_TICKS(200));
		HAL_GPIO_WritePin(USB_OTG_FS_PWR_EN_GPIO_Port, USB_OTG_FS_PWR_EN_Pin, 1);
		//HAL_UART_Receive_IT(&huart5, &ucRXBuff, 0);
		osDelay(MILISECONDS_TO_TICKS(200));
		HAL_GPIO_WritePin(USB_OTG_FS_PWR_EN_GPIO_Port, USB_OTG_FS_PWR_EN_Pin, 0);
		//HAL_UART_Receive_IT(&huart5, &ucRXBuff, 1);
		osDelay(MILISECONDS_TO_TICKS(3000));
	}

	osDelay(5);
  }
  /* USER CODE END StartJoystick */
}

/* sensorAcquistionTimerCallback function */
void sensorAcquistionTimerCallback(void *argument)
{
  /* USER CODE BEGIN sensorAcquistionTimerCallback */
	// Thread flag to start the task sensorsReading
	osThreadFlagsSet(SensorsReadingTaskHandle, SENSORS_READING_TIMER_INTERRUPT);
  /* USER CODE END sensorAcquistionTimerCallback */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
void checkEmergencySensors(void)
{
	// Check if it is emergency due overheat
	osMutexAcquire(statusMutexHandle, osWaitForever);

	// Check if the bumper is active
	if(cBumper)
	{
		if(emergency_sensors.bumper != EMERGENCY)
		{
			// Stop Motor
			local_cmd.read = NOT_READ;
			local_cmd.leftWheel = 0;
			local_cmd.rightWheel = 0;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

			emergency_sensors.bumper = EMERGENCY;
			emergency_sensors.read = NOT_READ;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
		}
	}
	else
	{
		if(emergency_sensors.bumper != SAFE)
		{
			emergency_sensors.bumper = SAFE;
			emergency_sensors.read = NOT_READ;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
		}
	}

	// Check if the stop button is active
	if(cStop)
	{
		if(emergency_sensors.stopButton != EMERGENCY)
		{
			// Stop Motor
			local_cmd.read = NOT_READ;
			local_cmd.leftWheel = 0;
			local_cmd.rightWheel = 0;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

			emergency_sensors.stopButton = EMERGENCY;
			emergency_sensors.read = NOT_READ;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
		}
	}
	else
	{
		if(emergency_sensors.stopButton != SAFE)
		{
			emergency_sensors.stopButton = SAFE;
			emergency_sensors.read = NOT_READ;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
		}
	}

	// Check if the floor sensor is active
	if(cFloor)
	{
		if(emergency_sensors.floorSensor != EMERGENCY)
		{
			// Stop Motor
			local_cmd.read = NOT_READ;
			local_cmd.leftWheel = 0;
			local_cmd.rightWheel = 0;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

			emergency_sensors.floorSensor = EMERGENCY;
			emergency_sensors.read = NOT_READ;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
		}
	}
	else
	{
		if(emergency_sensors.floorSensor != SAFE)
		{
			emergency_sensors.floorSensor = SAFE;
			emergency_sensors.read = NOT_READ;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
		}
	}

	// Check if the battery is overheated
	if(temp_sensors_struct.tempBattery > BATTERY_TEMP_THRESHOLD)
	{
		if(emergency_sensors.temperature[0] != EMERGENCY)
		{
			// Stop Motor
			local_cmd.read = NOT_READ;
			local_cmd.leftWheel = 0;
			local_cmd.rightWheel = 0;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

			emergency_sensors.temperature[0] = EMERGENCY;
			emergency_sensors.read = NOT_READ;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
		}
	}
	else
	{
		if(emergency_sensors.temperature[0] != SAFE)
		{
			emergency_sensors.temperature[0] = SAFE;
			emergency_sensors.read = NOT_READ;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
		}
	}

	// Check if the left motor is overheated
	if(temp_sensors_struct.tempLeftMotor > BATTERY_TEMP_THRESHOLD)
	{
		if(emergency_sensors.temperature[1] != EMERGENCY)
		{
			// Stop Motor
			local_cmd.read = NOT_READ;
			local_cmd.leftWheel = 0;
			local_cmd.rightWheel = 0;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

			emergency_sensors.temperature[1] = EMERGENCY;
			emergency_sensors.read = NOT_READ;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
		}
	}
	else
	{
		if(emergency_sensors.temperature[1] != SAFE)
		{
			emergency_sensors.temperature[1] = SAFE;
			emergency_sensors.read = NOT_READ;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
		}
	}

	// Check if the right motor is overheated
	if(temp_sensors_struct.tempRightMotor > BATTERY_TEMP_THRESHOLD)
	{
		if(emergency_sensors.temperature[2] != EMERGENCY)
		{
			// Stop Motor
			local_cmd.read = NOT_READ;
			local_cmd.leftWheel = 0;
			local_cmd.rightWheel = 0;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);


			emergency_sensors.temperature[2] = EMERGENCY;
			emergency_sensors.read = NOT_READ;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
		}
	}
	else
	{
		if(emergency_sensors.temperature[2] != SAFE)
		{
			emergency_sensors.temperature[2] = SAFE;
			emergency_sensors.read = NOT_READ;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
		}
	}

	// Check if the left motor is with overcurrent
	if(motors_current.dleftMotor > MOTOR_CURRENT_THRESHOLD)
	{
		if(emergency_sensors.motorsOvercurrent[0] != EMERGENCY)
		{
			// Stop Motor
			local_cmd.read = NOT_READ;
			local_cmd.leftWheel = 0;
			local_cmd.rightWheel = 0;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

			emergency_sensors.motorsOvercurrent[0] = EMERGENCY;
			emergency_sensors.read = NOT_READ;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
		}
	}
	else
	{
		if(emergency_sensors.motorsOvercurrent[0] != SAFE)
		{
			emergency_sensors.motorsOvercurrent[0] = SAFE;
			emergency_sensors.read = NOT_READ;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
		}
	}

	// Check if the right motor is with overcurrent
	if(motors_current.drightMotor > MOTOR_CURRENT_THRESHOLD)
	{
		if(emergency_sensors.motorsOvercurrent[1] != EMERGENCY)
		{
			// Stop Motor
			local_cmd.read = NOT_READ;
			local_cmd.leftWheel = 0;
			local_cmd.rightWheel = 0;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_LOCAL_CMD);

			emergency_sensors.motorsOvercurrent[1] = EMERGENCY;
			emergency_sensors.read = NOT_READ;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
		}
	}
	else
	{
		if(emergency_sensors.motorsOvercurrent[1] != SAFE)
		{
			emergency_sensors.motorsOvercurrent[1] = SAFE;
			emergency_sensors.read = NOT_READ;
			osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_EMERGENCY);
		}
	}
	// Release mutex
	osMutexRelease(statusMutexHandle);
}

/* USER CODE END Application */

