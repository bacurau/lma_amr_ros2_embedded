#pragma once

#include <stdint.h>

#include "mpmc.h"

/*************************************************************************************************/
/* Structs used to exchange data between Sensors Reading task and ROS
 * Publisher/Subscriber tast  */
/*************************************************************************************************/

// Definitions for connection
#define DISCONECTED 0
#define CONECTED 1

// Definitions for read
#define NOT_READ 0
#define READ 1

// Definitions for sent
#define NOT_SENT 0
#define SENT 1

// Definitions for ON/OFF
#define OFF 0
#define ON 1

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

typedef struct ultrassonicSensorsStruct {
  char sent;
  double ultrassonicSensors[4];
} ultrassonicSensorsStruct;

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
  char ultrassound[4];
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

typedef struct modeStausStruct {
  char mode;
  char emergency_status;
  int emergency_cause;
} modeStausStruct;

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

typedef struct callibrationVariables {
  double gyroOffset[3];
  double gyroGain[3];
  double accelerometerOffset[3];
  double accelerometergyroGain[3];
  double laserOffset[8];
  double laserGain[8];
  double ultrassonicOffset[8];
  double ultrassonicGain[8];
} callibrationVariables;

typedef union {
  uint8_t ui8[2];
  int16_t ui16;
} uint8_int16_union;

extern batteryStruct battery_sctruct;
// extern motorsCurrentStruct motors_current;
// extern laserSensorsStruct laser_sensors_struct;
// extern ultrassonicSensorsStruct ultrassonic_sensors_struct;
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

/* Global variable used to store, temporarily the Mode (rreceived by buttons or
 * IHM)*/
extern char cMode;

extern statusMessageStruct status_message[4];
extern commandStruct ROS_cmd;
extern lcdLedBuzzerDataStruct LCD_LED_buzzer_data;
extern callibrationVariables callibration_variables;

extern odometryStruct odometry_struct;
extern imuStruct imu_struct;
extern voltageCurrentStruct voltage_current_sctruct[12];

extern char EMERGENCY_ENABLE;

extern joystickStruct joystick_state;

extern modeStausStruct system_mode_status;

extern unsigned char ucNewCommand;
extern unsigned char ucIHMReceivBuff[16];
extern unsigned char ucRXBuff;

// Mpmc

extern struct mpmc_t battery_mpmc;
extern struct mpmc_t motors_mpmc;
extern struct mpmc_t laser_mpmc;
extern struct mpmc_t ultrassonic_sensors_mpmc;
extern struct mpmc_t temp_sensors_mpmc;
extern struct mpmc_t encoder_mpmc;

// TODO used for testing will be removed
extern bool task_missed_deadline_sent;
extern const char* task_missed_deadline_name;
extern uint32_t task_missed_deadline_amount;