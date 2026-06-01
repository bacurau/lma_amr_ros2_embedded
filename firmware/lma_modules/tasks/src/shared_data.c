#include "shared_data.h"

// Synchronization objects.
// MPMC
struct mpmc_t battery_mpmc;
struct mpmc_t motors_mpmc;
struct mpmc_t laser_mpmc;
struct mpmc_t ultrasonic_sensors_mpmc;
struct mpmc_t temp_sensors_mpmc;
struct mpmc_t encoder_mpmc;
struct mpmc_t emergency_sensors_mpmc;
// Mailboxes
osMessageQueueId_t g_joystick_driver_queue_handle = NULL;

// Sensors
batteryStruct battery_struct;
// motorsCurrentStruct motors_current;
// laserSensorsStruct laser_sensors_struct;
// ultrasonicSensorsStruct ultrasonic_sensors_struct;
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
unsigned char ucJetsonConnectedFlag = DISCONNECTED;

float TEST_LEFT_MOTOR_CURRENT, TEST_RIGHT_MOTOR_CURRENT;

/* Global variable used to store, temporarily the Mode (received by buttons or
 * IHM)*/
char cMode;

statusMessageStruct status_message[4];
commandStruct ROS_cmd;
lcdLedBuzzerDataStruct LCD_LED_buzzer_data;
calibrationVariables calibration_variables;

odometryStruct odometry_struct;
imuStruct imu_struct;
voltageCurrentStruct voltage_current_struct[12];

char EMERGENCY_ENABLE = 1;

joystickStruct joystick_state;

// System mode and state
modeStatusStruct system_mode_status;

unsigned char ucNewCommand;
unsigned char ucIHMReceiveBuff[16];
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