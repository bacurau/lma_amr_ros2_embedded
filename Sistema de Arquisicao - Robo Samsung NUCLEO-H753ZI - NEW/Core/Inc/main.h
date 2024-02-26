/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2020 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "FreeRTOSConfig.h"
/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define ALIGN_OUT0_Pin GPIO_PIN_2
#define ALIGN_OUT0_GPIO_Port GPIOE
#define IN_OUT_JETSON_ARM1_Pin GPIO_PIN_3
#define IN_OUT_JETSON_ARM1_GPIO_Port GPIOE
#define IN_OUT_JETSON_ARM2_Pin GPIO_PIN_4
#define IN_OUT_JETSON_ARM2_GPIO_Port GPIOE
#define ALIGN_OUT1_Pin GPIO_PIN_5
#define ALIGN_OUT1_GPIO_Port GPIOE
#define ALIGN_OUT2_Pin GPIO_PIN_6
#define ALIGN_OUT2_GPIO_Port GPIOE
#define B1_Pin GPIO_PIN_13
#define B1_GPIO_Port GPIOC
#define ALIGN_IN1_Pin GPIO_PIN_2
#define ALIGN_IN1_GPIO_Port GPIOF
#define Floor_Sensor_Pin GPIO_PIN_3
#define Floor_Sensor_GPIO_Port GPIOF
#define Stop_Button_Pin GPIO_PIN_4
#define Stop_Button_GPIO_Port GPIOF
#define ALIGN_IN2_Pin GPIO_PIN_8
#define ALIGN_IN2_GPIO_Port GPIOF
#define Bumper_Pin GPIO_PIN_10
#define Bumper_GPIO_Port GPIOF
#define LD1_Pin GPIO_PIN_0
#define LD1_GPIO_Port GPIOB
#define MOTOR1_EN_Pin GPIO_PIN_0
#define MOTOR1_EN_GPIO_Port GPIOG
#define MOTOR1_DIR_Pin GPIO_PIN_1
#define MOTOR1_DIR_GPIO_Port GPIOG
#define ALIGN_OUT5_Pin GPIO_PIN_7
#define ALIGN_OUT5_GPIO_Port GPIOE
#define ALIGN_OUT6_Pin GPIO_PIN_8
#define ALIGN_OUT6_GPIO_Port GPIOE
#define ALIGN_IN7_Pin GPIO_PIN_10
#define ALIGN_IN7_GPIO_Port GPIOE
#define JETSON_POWER_Pin GPIO_PIN_12
#define JETSON_POWER_GPIO_Port GPIOE
#define JETSON_OK_Pin GPIO_PIN_13
#define JETSON_OK_GPIO_Port GPIOE
#define SPI3_CS_SD_CARD_Pin GPIO_PIN_14
#define SPI3_CS_SD_CARD_GPIO_Port GPIOE
#define USB_JOYSTICK_EN_Pin GPIO_PIN_15
#define USB_JOYSTICK_EN_GPIO_Port GPIOE
#define RELE_AUX_1_Pin GPIO_PIN_10
#define RELE_AUX_1_GPIO_Port GPIOB
#define RELE_AUX_2_Pin GPIO_PIN_11
#define RELE_AUX_2_GPIO_Port GPIOB
#define ALIGN_OUT4_Pin GPIO_PIN_12
#define ALIGN_OUT4_GPIO_Port GPIOB
#define LD3_Pin GPIO_PIN_14
#define LD3_GPIO_Port GPIOB
#define STLINK_RX_Pin GPIO_PIN_8
#define STLINK_RX_GPIO_Port GPIOD
#define STLINK_TX_Pin GPIO_PIN_9
#define STLINK_TX_GPIO_Port GPIOD
#define USB_OTG_FS_PWR_EN_Pin GPIO_PIN_10
#define USB_OTG_FS_PWR_EN_GPIO_Port GPIOD
#define ALIGN_IN4_Pin GPIO_PIN_11
#define ALIGN_IN4_GPIO_Port GPIOD
#define ALIGN_IN5_Pin GPIO_PIN_13
#define ALIGN_IN5_GPIO_Port GPIOD
#define BUZZER_Pin GPIO_PIN_14
#define BUZZER_GPIO_Port GPIOD
#define BT5_Pin GPIO_PIN_15
#define BT5_GPIO_Port GPIOD
#define MOTOR2_EN_Pin GPIO_PIN_2
#define MOTOR2_EN_GPIO_Port GPIOG
#define MOTOR2_DIR_Pin GPIO_PIN_3
#define MOTOR2_DIR_GPIO_Port GPIOG
#define BT1_Pin GPIO_PIN_4
#define BT1_GPIO_Port GPIOG
#define BT2_Pin GPIO_PIN_5
#define BT2_GPIO_Port GPIOG
#define BT3_Pin GPIO_PIN_6
#define BT3_GPIO_Port GPIOG
#define USB_OTG_FS_OVCR_Pin GPIO_PIN_7
#define USB_OTG_FS_OVCR_GPIO_Port GPIOG
#define BT4_Pin GPIO_PIN_8
#define BT4_GPIO_Port GPIOG
#define ARM_ENABLE_M1_Pin GPIO_PIN_15
#define ARM_ENABLE_M1_GPIO_Port GPIOA
#define RELE_AUX_3_Pin GPIO_PIN_11
#define RELE_AUX_3_GPIO_Port GPIOC
#define ALIGN_EN_Pin GPIO_PIN_0
#define ALIGN_EN_GPIO_Port GPIOD
#define ALIGN_CLOSE_Pin GPIO_PIN_1
#define ALIGN_CLOSE_GPIO_Port GPIOD
#define LED1_Pin GPIO_PIN_3
#define LED1_GPIO_Port GPIOD
#define LED2_Pin GPIO_PIN_4
#define LED2_GPIO_Port GPIOD
#define ALIGN_IN0_Pin GPIO_PIN_5
#define ALIGN_IN0_GPIO_Port GPIOD
#define LED3_Pin GPIO_PIN_6
#define LED3_GPIO_Port GPIOD
#define ADIS_DR_Pin GPIO_PIN_10
#define ADIS_DR_GPIO_Port GPIOG
#define ADIS_SYNC_Pin GPIO_PIN_12
#define ADIS_SYNC_GPIO_Port GPIOG
#define ALIGN_IN3_Pin GPIO_PIN_15
#define ALIGN_IN3_GPIO_Port GPIOG
#define ALIGN_OUT3_Pin GPIO_PIN_6
#define ALIGN_OUT3_GPIO_Port GPIOB
#define ARM_ENABLE_M2_Pin GPIO_PIN_7
#define ARM_ENABLE_M2_GPIO_Port GPIOB
#define ALIGN_IN6_Pin GPIO_PIN_0
#define ALIGN_IN6_GPIO_Port GPIOE
#define LD2_Pin GPIO_PIN_1
#define LD2_GPIO_Port GPIOE
/* USER CODE BEGIN Private defines */

/*************************************************************************************************/
/* Timer periodos definitions                                                                    */
/*************************************************************************************************/

#define MILISECONDS_TO_TICKS(MS)			(MS*configTICK_RATE_HZ/1000)

#define PUBLISHER_PERIOD_MS  	   			50.0    // in miliseconds
#define TICKS_PUBLISHER_PERIOD_MS 			MILISECONDS_TO_TICKS(PUBLISHER_PERIOD_MS)  // in ticks

#define SENSORS_TIMER_PERIOD 	   			PUBLISHER_PERIOD_MS   // in miliseconds
#define TICKS_SENSORS_TIMER_PERIOD 			(SENSORS_TIMER_PERIOD/1000*configTICK_RATE_HZ)  // in ticks

#define SYSTEM_CONTROLLER_TIMEOUT_MS  		(10*PUBLISHER_PERIOD_MS)
#define TICKS_SYSTEM_CONTROLLER_TIMEOUT		MILISECONDS_TO_TICKS(SYSTEM_CONTROLLER_TIMEOUT_MS)

#define MOTORS_COMMAND_TIMEOUT_MS     		(2.5*SYSTEM_CONTROLLER_TIMEOUT_MS)
#define TICKS_MOTORS_COMMAND_TIMEOUT		MILISECONDS_TO_TICKS(MOTORS_COMMAND_TIMEOUT_MS)

#define JETSON_CONNECTION_TIMEOUT			0.5 // in sec
#define JETSON_CONNECTION_TIMEOUT_COUNTS	(JETSON_CONNECTION_TIMEOUT*1000/PUBLISHER_PERIOD_MS)

#define MOTOR_MUSIC_HISTERESYS_TIEMOUT_S    10
#define MOTOR_MUSIC_HISTERESYS_TIEMOUT      (MOTOR_MUSIC_HISTERESYS_TIEMOUT_S/(PUBLISHER_PERIOD_MS/1000.0))



/*************************************************************************************************/
/* Motor definitions                                                                             */
/*************************************************************************************************/
// Vehicle definitions
//#define WHEELS_RADIUS    		        0.11418
#define LEFT_WHEEL_RADIUS    			0.102873//0.102736//0.1127
#define RIGHT_WHEEL_RADIUS    			0.102759//0.1026226//0.1126
#define RIGHT_LEFT_WHEEL_PROPORTION     (RIGHT_WHEEL_RADIUS/LEFT_WHEEL_RADIUS)
#define WHEELS_DISTANCE       			(0.742188) //0.746311   0.7717
#define GEARBOX_RATIO               	70
#define INTEGER_RATIO				    1000

#define DEFAULT_SPEED					3
#define MAXIMUM_SPEED					7
#define MINIMUM_SPEED					0.5
#define SPEED_INCREMENT					0.5
#define DEAD_ZONE_JOYSTICK				0.1


// Motors definitions
#define RUN   							0
#define BREAK 							1
#define CW    							0
#define CCW   							1
#define MOTOR_MAX_SPEED 				5.0 // in m/s
#define MOTOR_DAC_FACTOR 				(4095 / MOTOR_MAX_SPEED)
#define RUN_CMD	 					    1
#define FREE_CMD	 					2
#define STOP_CMD	 					3

#define YES					 			1
#define NO					 			0
#define GET_ENCODER_UART	 			NO
#define SEND_ANALOG_COMMANDS 			NO
/*************************************************************************************************/
/* Mode and status definitions and flags                                                         */
/*************************************************************************************************/

//SystemController mode
#define CONFIGURING     				0
#define FREE							1
#define LOCAL							2
#define CALIBRATING						3
#define ROS								4
#define LOCKED							5
#define INIT_MODE						ROS

//SystemControllerEmergency status
#define SAFE     						0
#define PRE_EMERGENCY     				1
#define EMERGENCY	     				2



//Emergency causes flags
#define NO_EMERGENCY		    		0x00000000

#define STOP_BUTTON     				0x00000001
#define BUMPER		     				0x00000002
#define FLOOR							0x00000004
#define OVERHEAT_BATTERY    			0x00000008
#define OVERHEAT_LEFT_MOTOR 			0x00000010
#define OVERHEAT_RIGHT_MOTOR  			0x00000020
#define OVERCURRENT_LEFT_MOTOR 			0x00000040
#define OVERCURRENT_RIGHT_MOTOR  		0x00000080
#define COMMUNICATION_TIMEOUT 			0x00000100
#define EMERGENCY_MASK          		(STOP_BUTTON | BUMPER | FLOOR | OVERHEAT_BATTERY | OVERHEAT_LEFT_MOTOR | OVERHEAT_RIGHT_MOTOR | OVERCURRENT_LEFT_MOTOR | OVERCURRENT_RIGHT_MOTOR)// | COMMUNICATION_TIMEOUT)

//Pre-emergency causes
#define ULTRASSOUND_FRONT   			0x00001000
#define ULTRASSOUND_BACK    			0x00002000
#define ULTRASSOUND_LEFT    			0x00004000
#define ULTRASSOUND_RIGHT   			0x00008000
#define LASER_FRONT_LEFT    			0x00010000
#define LASER_FRONT_RIGHT   			0x00020000
#define LASER_LEFT_LEFT     			0x00040000
#define LASER_LEFT_RIGHT    			0x00080000
#define LASER_RIGHT_LEFT    			0x00100000
#define LASER_RIGHT_RIGHT   			0x00200000
#define LASER_BACK_LEFT     			0x00400000
#define LASER_BACK_RIGHT    			0x00800000
#define PRE_EMERGENCY_MASK 				(ULTRASSOUND_FRONT | ULTRASSOUND_BACK | ULTRASSOUND_LEFT | ULTRASSOUND_RIGHT | LASER_FRONT_LEFT | LASER_FRONT_RIGHT | LASER_LEFT_LEFT | LASER_LEFT_RIGHT | LASER_RIGHT_LEFT | LASER_RIGHT_RIGHT | LASER_BACK_LEFT | LASER_BACK_RIGHT)


// Local inputs (Buttons, joystick, IHM) input controller flags
#define LOCAL_INTERFACE_FLAG_TIMEOUT			0xFFFFFFFEU
#define JOYSTICK_EVENT							0x00000001U
#define IHM_EVENT								0x00000002U
#define BUTTONS_EVENT							0x00000004U
#define LOCAL_INTERFACE_EVENT					(JOYSTICK_EVENT | IHM_EVENT | BUTTONS_EVENT)
#define LOCAL_INTERFACE_WAIT_PERIOD_MS  		40 // in ms
#define TICKS_LOCAL_INTERFACE_WAIT_PERIOD		MILISECONDS_TO_TICKS(LOCAL_INTERFACE_WAIT_PERIOD_MS)  // in ticks

// Motor controller flags
#define MOTOR_CONTROLLER_FLAG_TIMEOUT			0xFFFFFFFEU
#define MOTOR_CONTROLLER_NEW_COMMAND			0x00000001U

// Sensors reading flags
#define SENSORS_READING_FLAG_TIMEOUT			0xFFFFFFFEU
#define SENSORS_READING_TIMER_INTERRUPT			0x00000001U

// System controller flags
#define SYSTEM_CONTROLLER_FLAG_TIMEOUT			0xFFFFFFFEU
#define SYSTEM_CONTROLLER_FLAG_ROS_CMD			0X00000001U
#define SYSTEM_CONTROLLER_FLAG_LOCAL_CMD		0X00000002U
#define SYSTEM_CONTROLLER_FLAG_MODE				0X00000004U
#define SYSTEM_CONTROLLER_FLAG_SENSORS_READY	0X00000008U
#define SYSTEM_CONTROLLER_FLAG_EMERGENCY		0X00000010U
#define SYSTEM_CONTROLLER_FLAG_ALL				(SYSTEM_CONTROLLER_FLAG_ROS_CMD | SYSTEM_CONTROLLER_FLAG_LOCAL_CMD | SYSTEM_CONTROLLER_FLAG_MODE | SYSTEM_CONTROLLER_FLAG_SENSORS_READY | SYSTEM_CONTROLLER_FLAG_EMERGENCY)

// LCD and LED controller flags
#define LCD_LED_CONTROLLER_FLAG_TIMEOUT			0xFFFFFFFEU
#define LCD_LED_CONTROLLER_FLAG_LCD_UPDATE		0X00000001U
#define LCD_LED_CONTROLLER_FLAG_LED_UPDATE		0X00000002U
#define LCD_LED_CONTROLLER_FLAG_EVENT			( LCD_LED_CONTROLLER_FLAG_LCD_UPDATE | LCD_LED_CONTROLLER_FLAG_LED_UPDATE )
#define LCD_LED_CONTROLLER_WAIT_PERIOD_MS  	    200 // in ms
#define TICKS_LCD_LED_CONTROLLER_WAIT_PERIOD	MILISECONDS_TO_TICKS(LCD_LED_CONTROLLER_WAIT_PERIOD_MS)  // in ticks
/*************************************************************************************************/
/* Wake up event flag                                                                            */
/*************************************************************************************************/

#define WAKE_UP_EVENT_FLAG 					0x1U


/*************************************************************************************************/
/* Sensors definitions                                                                           */
/*************************************************************************************************/

// Thresholds of pre-emergency status
#define ULTRASSOUND_THRESHOLD				0.05
#define LASER_THRESHOLD						0.05
#define BATTERY_TEMP_THRESHOLD				60.0
#define MOTORS_TEMP_THRESHOLD				60.0
#define MOTOR_CURRENT_THRESHOLD             40.0

// Encoder definitions
#define PI   								3.14159265358979323846
#define TIMESTAMP_PERIOD 					0.001 		// encoder's timer period in seconds
#define ENCODER_PULSES          			2000  	// number of encoder's pulses per revolution
#define ENCODER_CONSTANT_VELOCITY 			(((2*PI)/(ENCODER_PULSES*TIMESTAMP_PERIOD))/GEARBOX_RATIO) // results in wheel distance in rad/s
#define ENCODER_CONSTANT_POSITION 			(((2*PI)/ENCODER_PULSES)/GEARBOX_RATIO) // results in wheel distance in rad

// Ultrassonic sensors
#define ULTRASSOUND_FIELD_OF_VIEW 			0.139626 // 8 degrees
#define ULTRASSOUND_MIN_RANGE 				0.08 // 8 cm
#define ULTRASSOUND_MAX_RANGE 				0.8  // 80 cm
#define ULTRASSOUND_ANALOG_LSB				(3.3/65535)

#define ULTRASSONIC_ANGULAR_COEF   			(1.21/19.86)
#define ULTRASSONIC_LINEAR_COEF    			-25.0

// Battery
#define BATTERY_CAPACITY 					20 //Ah
#define BATTERY_MAX_VOLTAGE 				41.50
#define BATTERY_MAX_VOLTAGE_AD 				2.938
#define BATTERY_MIN_VOLTAGE 				36.2
#define BATTERY_SAMPLE_CURRENT 				30.00
#define BATTERY_SAMPLE_CURRENT_AD 			1.914
#define BATTERY_CURRENT_ANALOG_LSB 			(3.3/65535)
#define BATTERY_VOLTAGE_ANALOG_LSB 			(3.3/65535)
#define BATTERY_CURRENT_ANALOG_LSB 			(3.3/65535)
#define BATTERY_UPDATE_PERIOD				2 //in seconds
#define BATTERY_UPDATE_PERIOD_IN_SAMPLES	((BATTERY_UPDATE_PERIOD*1000)/SENSORS_TIMER_PERIOD)

#define BATTERY_VOLTAGE_ANGULAR_COEF   				(BATTERY_VOLTAGE_ANALOG_LSB*BATTERY_MAX_VOLTAGE/BATTERY_MAX_VOLTAGE_AD)
#define BATTERY_VOLTAGE_LINEAR_COEF    				0.0
#define BATTERY_CURRENT_ANGULAR_COEF   				(BATTERY_CURRENT_ANALOG_LSB*BATTERY_SAMPLE_CURRENT/BATTERY_SAMPLE_CURRENT_AD)
#define BATTERY_CURRENT_LINEAR_COEF    				0.0

// Motors current sensors
#define ADC_REF                             3.3
#define ADC_BITS                            16
#define ADC_LSB                             (ADC_REF / ((2^ADC_BITS)-1)) // V/bit
#define MOTOR_CURRENT_SENSITIVITY           (1 / 0.040) // A/V
#define MOTOR_CURRENT_ANGULAR_COEF          (ADC_LSB * MOTOR_CURRENT_SENSITIVITY)
#define MOTOR_CURRENT_LINEAR_COEF           0.0


#define VOLTAGE_SENSOR_ANGULAR_COEF   				(BATTERY_VOLTAGE_ANALOG_LSB*BATTERY_MAX_VOLTAGE/BATTERY_MAX_VOLTAGE_AD)
#define VOLTAGE_SENSOR_LINEAR_COEF    				0.0
#define CURRENT_SENSOR_ANGULAR_COEF   				(BATTERY_CURRENT_ANALOG_LSB*BATTERY_SAMPLE_CURRENT/BATTERY_SAMPLE_CURRENT_AD)
#define CURRENT_SENSOR_LINEAR_COEF    				0.0

// IMU
#define IMU_LINEAR_ACCELARATION_COVARIANCE_0 0
#define IMU_LINEAR_ACCELARATION_COVARIANCE_1 0
#define IMU_LINEAR_ACCELARATION_COVARIANCE_2 0
#define IMU_LINEAR_ACCELARATION_COVARIANCE_3 0
#define IMU_LINEAR_ACCELARATION_COVARIANCE_4 0
#define IMU_LINEAR_ACCELARATION_COVARIANCE_5 0
#define IMU_LINEAR_ACCELARATION_COVARIANCE_6 0
#define IMU_LINEAR_ACCELARATION_COVARIANCE_7 0
#define IMU_LINEAR_ACCELARATION_COVARIANCE_8 0

#define IMU_ANGULAR_VELOCITY_COVARIANCE_0 0
#define IMU_ANGULAR_VELOCITY_COVARIANCE_1 0
#define IMU_ANGULAR_VELOCITY_COVARIANCE_2 0
#define IMU_ANGULAR_VELOCITY_COVARIANCE_3 0
#define IMU_ANGULAR_VELOCITY_COVARIANCE_4 0
#define IMU_ANGULAR_VELOCITY_COVARIANCE_5 0
#define IMU_ANGULAR_VELOCITY_COVARIANCE_6 0
#define IMU_ANGULAR_VELOCITY_COVARIANCE_7 0
#define IMU_ANGULAR_VELOCITY_COVARIANCE_8 0

#define IMU_ORIENTATION_COVARIANCE_0 0
#define IMU_ORIENTATION_COVARIANCE_1 0
#define IMU_ORIENTATION_COVARIANCE_2 0
#define IMU_ORIENTATION_COVARIANCE_3 0
#define IMU_ORIENTATION_COVARIANCE_4 0
#define IMU_ORIENTATION_COVARIANCE_5 0
#define IMU_ORIENTATION_COVARIANCE_6 0
#define IMU_ORIENTATION_COVARIANCE_7 0
#define IMU_ORIENTATION_COVARIANCE_8 0

// Laser sensors
#define LASER_FIELD_OF_VIEW 			0.00872665 // 0.5 degrees
#define LASER_MIN_RANGE 				0.0   // 0 m
#define LASER_MAX_RANGE 				40.0  // 40 m


/*************************************************************************************************/
/* Structs used to exchange data between Sensors Reading task and ROS Publisher/Subscriber tast  */
/*************************************************************************************************/

// Definitions for read
#define NOT_READ 	0
#define READ 	 	1

// Definitions for sent
#define NOT_SENT 	0
#define SENT 	 	1

// Definitions for connection
#define DISCONECTED 0
#define CONECTED 	1

// Definitions for ON/OFF
#define OFF			0
#define ON		 	1

typedef struct modeStausStruct
{
  char mode;
  char emergency_status;
  int emergency_cause;
} modeStausStruct;

typedef struct jetsonStateStruct
{
  char on_off;
  char connection;
} jetsonStateStruct;

typedef struct joystickStruct
{
  char read;
  float fAnalog_L_X;
  float fAnalog_L_Y;
  float fAnalog_R_X;
  float fAnalog_R_Y;
  char fBt_A;
  char fBt_B;
  char fBt_X;
  char fBt_Y;
  char fBt_UP;
  char fBt_RIGHT;
  char fBt_DOWN;
  char fBt_LEFT;
  char fBt_START;
  char fBt_BACK;
  char fBt_RT;
  char fBt_LT;
  char fBt_RB;
  char fBt_LB;
} joystickStruct;

typedef struct commandStruct
{
  char read;
  double leftWheel;
  double rightWheel;
  unsigned int cmd;
} commandStruct;

typedef struct lcdLedBuzzerDataStruct
{
  char leds[3];
  char buzzer;
  char msgDisplayLine1[20];
  char msgDisplayLine2[20];
  char msgDisplayLine3[20];
  char msgDisplayLine4[20];
} lcdLedBuzzerDataStruct;

// Struct to store the encoder
typedef struct encoderStruct
{
  char sent;
  double velocityLeft;
  double velocityRight;
  double positionLeft;
  double positionRight;
} encoderStruct;

// Struct to store the odometry
typedef struct odometryStruct
{
  char sent;
  double position[3];
  double orientation[4];
  double velocityPosition[3];
  double velocityOrientation[3];
} odometryStruct;


typedef struct tempSensorsStruct
{
  char sent;
  double tempLeftMotor;
  double tempRightMotor;
  double tempBattery;
  double tempAir;
} tempSensorsStruct;

typedef struct ultrassonicSensorsStruct
{
  char sent;
  double ultrassonicSensors[4];
} ultrassonicSensorsStruct;

typedef struct laserSensorsStruct
{
  char sent;
  double laserSensors[8];
} laserSensorsStruct;

typedef struct imuStruct
{
  char sent;
  double linearAcceleration[3];
  //double linearAccelerationCovariance[9];
  double angularVelocity[3];
  //double angularVelocityCovariance[3];
  double orientation[4];
  //double orientationCovariance[4];
} imuStruct;

typedef struct batteryStruct
{
  char sent;
  double dVoltage;
  double dCurrent;
  double dCharge;
  double dPercentage;
  double dConsumedPower;
} batteryStruct;

typedef struct voltageCurrentStruct
{
  char sent;
  double dVoltage;
  double dCurrent;
  double dPower;
} voltageCurrentStruct;

typedef struct motorsCurrentStruct
{
  char sent;
  double dleftMotor;
  double drightMotor;
} motorsCurrentStruct;

typedef struct EmergencySensorsStruct
{
  char read;
  char status;
  char stopButton;
  char bumper;
  char floorSensor;
  char motorsOvercurrent[2];
  char temperature[3];
  char ultrassound[4];
  char mini_lidar[8];
} EmergencySensorsStruct;

typedef struct statusMessageStruct
{
  char sent;
  char hardwareId[2];
  char status;
  char message[30];
} statusMessageStruct;

typedef struct callibrationVariables
{
  double gyroOffset[3];
  double gyroGain[3];
  double accelerometerOffset[3];
  double accelerometergyroGain[3];
  double laserOffset[8];
  double laserGain[8];
  double ultrassonicOffset[8];
  double ultrassonicGain[8];
} callibrationVariables;

typedef union
{
   uint8_t ui8[2];
   int16_t ui16;
} uint8_int16_union;

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
