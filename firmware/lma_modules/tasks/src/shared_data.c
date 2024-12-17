#include "shared_data.h"

// Synchronization objects.
struct mpmc_t battery_mpmc;
struct mpmc_t motors_mpmc;
struct mpmc_t laser_mpmc;
struct mpmc_t ultrassonic_sensors_mpmc;
struct mpmc_t temp_sensors_mpmc;
struct mpmc_t encoder_mpmc;
struct mpmc_t emergency_sensors_mpmc;

// Sensors
batteryStruct battery_sctruct;
// motorsCurrentStruct motors_current;
// laserSensorsStruct laser_sensors_struct;
// ultrassonicSensorsStruct ultrassonic_sensors_struct;
// tempSensorsStruct temp_sensors_struct;
// encoderStruct encoder_struct;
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

/* Global variable used to store, temporarily the Mode (rreceived by buttons or
 * IHM)*/
char cMode;

statusMessageStruct status_message[4];
commandStruct ROS_cmd;
lcdLedBuzzerDataStruct LCD_LED_buzzer_data;
callibrationVariables callibration_variables;

odometryStruct odometry_struct;
imuStruct imu_struct;
voltageCurrentStruct voltage_current_sctruct[12];

char EMERGENCY_ENABLE = 1;

joystickStruct joystick_state;

// System mode and state
modeStausStruct system_mode_status;

unsigned char ucNewCommand;
unsigned char ucIHMReceivBuff[16];
unsigned char ucRXBuff;

// This variables weren't being used in the code, so they are being kept just
// in case as comments.

// // INA219 variables
// INA219Struct INA219Readings[NUMBER_INA219];

// // LM75 variables
// float fTemperatures[NUMBER_LM75];

// TODO used for testing will be removed
bool task_missed_deadline_sent = true;
const char* task_missed_deadline_name = NULL;
uint32_t task_missed_deadline_amount = 0;