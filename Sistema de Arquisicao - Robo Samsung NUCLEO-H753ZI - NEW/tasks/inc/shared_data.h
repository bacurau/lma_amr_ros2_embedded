#pragma once

// Definitions for connection
#define DISCONECTED 0
#define CONECTED 	1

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

typedef struct jetsonStateStruct
{
  char on_off;
  char connection;
} jetsonStateStruct;

extern batteryStruct battery_sctruct;
extern motorsCurrentStruct motors_current;
extern laserSensorsStruct laser_sensors_struct;
extern ultrassonicSensorsStruct ultrassonic_sensors_struct;
extern tempSensorsStruct temp_sensors_struct;
extern encoderStruct encoder_struct;
extern EmergencySensorsStruct emergency_sensors;

extern commandStruct local_cmd;
extern commandStruct motor_cmd;

extern char cInitBat;

// Jetson status
extern jetsonStateStruct jetson_status;
extern unsigned int uiJetsonConnectionCount;
extern unsigned char ucJetsonConnectedFlag;

extern float TEST_LEFT_MOTOR_CURRENT, TEST_RIGHT_MOTOR_CURRENT;
