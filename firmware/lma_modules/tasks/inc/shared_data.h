#pragma once

#include <stdint.h>

#include "joystick_driver.h"
#include "mpmc.h"

/*************************************************************************************************/
/* Structs used to exchange data between Sensors Reading task and ROS
 * Publisher/Subscriber task  */
/*************************************************************************************************/

// Definitions for connection
#define DISCONNECTED 0
#define CONNECTED    1

// Definitions for read
#define NOT_READ 0
#define READ     1

// Definitions for sent
#define NOT_SENT 0
#define SENT     1

// Definitions for ON/OFF
#define OFF 0
#define ON  1

// Sensors
typedef struct batteryStruct {
  char sent;
  double dVoltage;
  double dCurrent;
  double dCharge;
  double dPercentage;
  double dConsumedPower;
} batteryStruct;

typedef struct motorsCurrentStruct {
  char sent;
  double dleftMotor;
  double drightMotor;
} motorsCurrentStruct;

typedef struct laserSensorsStruct {
  char sent;
  double laserSensors[8];
} laserSensorsStruct;

typedef struct ultrasonicSensorsStruct {
  char sent;
  double ultrasonicSensors[4];
} ultrasonicSensorsStruct;

typedef struct tempSensorsStruct {
  char sent;
  double tempLeftMotor;
  double tempRightMotor;
  double tempBattery;
  double tempAir;
} tempSensorsStruct;

// Struct to store the encoder
typedef struct encoderStruct {
  char sent;
  double velocityLeft;
  double velocityRight;
  double positionLeft;
  double positionRight;
} encoderStruct;

typedef struct EmergencySensorsStruct {
  char read;
  char status;
  char stopButton;
  char bumper;
  char floorSensor;
  char motorsOvercurrent[2];
  char temperature[3];
  char ultrasound[4];
  char mini_lidar[8];
} EmergencySensorsStruct;

// Misc

typedef struct commandStruct {
  char read;
  double leftWheel;
  double rightWheel;
  unsigned int cmd;
} commandStruct;

typedef struct jetsonStateStruct {
  char on_off;
  char connection;
} jetsonStateStruct;

typedef struct modeStatusStruct {
  char mode;
  char emergency_status;
  int emergency_cause;
} modeStatusStruct;

typedef struct joystickStruct {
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

typedef struct lcdLedBuzzerDataStruct {
  char leds[3];
  char buzzer;
  char msgDisplayLine1[20];
  char msgDisplayLine2[20];
  char msgDisplayLine3[20];
  char msgDisplayLine4[20];
} lcdLedBuzzerDataStruct;

// Struct to store the odometry
typedef struct odometryStruct {
  char sent;
  double position[3];
  double orientation[4];
  double velocityPosition[3];
  double velocityOrientation[3];
} odometryStruct;

typedef struct imuStruct {
  char sent;
  double linearAcceleration[3];
  // double linearAccelerationCovariance[9];
  double angularVelocity[3];
  // double angularVelocityCovariance[3];
  double orientation[4];
  // double orientationCovariance[4];
} imuStruct;

typedef struct voltageCurrentStruct {
  char sent;
  double dVoltage;
  double dCurrent;
  double dPower;
} voltageCurrentStruct;

typedef struct statusMessageStruct {
  char sent;
  char hardwareId[2];
  char status;
  char message[30];
} statusMessageStruct;

typedef struct calibrationVariables {
  double gyroOffset[3];
  double gyroGain[3];
  double accelerometerOffset[3];
  double accelerometerGyroGain[3];
  double laserOffset[8];
  double laserGain[8];
  double ultrasonicOffset[8];
  double ultrasonicGain[8];
} calibrationVariables;

typedef union {
  uint8_t ui8[2];
  int16_t ui16;
} uint8_int16_union;

extern batteryStruct battery_struct;
// extern motorsCurrentStruct motors_current;
// extern laserSensorsStruct laser_sensors_struct;
// extern ultrasonicSensorsStruct ultrasonic_sensors_struct;
// extern tempSensorsStruct temp_sensors_struct;
// extern encoderStruct encoder_struct;
extern EmergencySensorsStruct emergency_sensors;

extern commandStruct local_cmd;
extern commandStruct motor_cmd;

extern char cInitBat;

// Jetson status
extern jetsonStateStruct jetson_status;
extern unsigned int uiJetsonConnectionCount;
extern unsigned char ucJetsonConnectedFlag;

extern float TEST_LEFT_MOTOR_CURRENT, TEST_RIGHT_MOTOR_CURRENT;

/* Global variable used to store, temporarily the Mode (received by buttons or
 * IHM)*/
extern char cMode;

extern statusMessageStruct status_message[4];
extern commandStruct ROS_cmd;
extern lcdLedBuzzerDataStruct LCD_LED_buzzer_data;
extern calibrationVariables calibration_variables;

extern odometryStruct odometry_struct;
extern imuStruct imu_struct;
extern voltageCurrentStruct voltage_current_struct[12];

extern char EMERGENCY_ENABLE;

extern joystickStruct joystick_state;

extern modeStatusStruct system_mode_status;

extern unsigned char ucNewCommand;
extern unsigned char ucIHMReceiveBuff[16];
extern unsigned char ucRXBuff;

// Inter thread queues:
// Mpmc
extern struct mpmc_t battery_mpmc;
extern struct mpmc_t motors_mpmc;
extern struct mpmc_t laser_mpmc;
extern struct mpmc_t ultrasonic_sensors_mpmc;
extern struct mpmc_t temp_sensors_mpmc;
extern struct mpmc_t encoder_mpmc;

// Mailboxes
typedef controller_report_t kJoystickDriverQueueMessageType;
#define kJoystickDriverQueueNumberOfItems UINT32_C(1)
extern osMessageQueueId_t g_joystick_driver_queue_handle;

// TODO used for testing will be removed
extern bool task_missed_deadline_sent;
extern const char* task_missed_deadline_name;
extern uint32_t task_missed_deadline_amount;