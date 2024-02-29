#include "shared_data.h"

// Sensors
batteryStruct battery_sctruct;
motorsCurrentStruct motors_current;
laserSensorsStruct laser_sensors_struct;
ultrassonicSensorsStruct ultrassonic_sensors_struct;
tempSensorsStruct temp_sensors_struct;
encoderStruct encoder_struct;
EmergencySensorsStruct emergency_sensors;

// Misc
commandStruct local_cmd;
commandStruct motor_cmd;

// Flag to sinalize that the battery level was calculated
char cInitBat = 0;

// Jetson status
jetsonStateStruct jetson_status;
unsigned int uiJetsonConnectionCount = 0;
unsigned char ucJetsonConnectedFlag = DISCONECTED;

float TEST_LEFT_MOTOR_CURRENT, TEST_RIGHT_MOTOR_CURRENT;
