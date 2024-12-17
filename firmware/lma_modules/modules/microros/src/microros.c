/*
 * microros.c
 *
 *  Created on: Jun 19, 2021
 *      Author: bacurau
 */

// TODO move all msg initialization and publishing to its own files

// STM32 includes
#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "main.h"

// LMA sources
#include "error_handling.h"
#include "microros.h"
#include "microros/msg_helper.h"
#include "monitor.h"
#include "mpmc.h"
#include "rcl/types.h"
#include "shared_data.h"
#include "task.h"
#include "tasks_parameters.h"
#include "utils.h"

// C standard library
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

//
#include <rcl/error_handling.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <rmw_microxrcedds_c/config.h>
#include <rosidl_runtime_c/string.h>
#include <sensor_msgs/msg/imu.h>          // for the Analog Devices IMU
#include <sensor_msgs/msg/joint_state.h>  // for the encoder msg
#include <sensor_msgs/msg/range.h>        // for the ultrassonic and laser distance sensors
#include <std_msgs/msg/header.h>
#include <std_msgs/msg/int32.h>
#include <uxr/client/transport.h>
//#include <sensor_msgs/msg/laser_scan.h>              // for the laser sensors - NOT THE BEST OPTION
#include <diagnostic_msgs/msg/diagnostic_array.h>  // holds the status of the components of the robot
#include <geometry_msgs/msg/twist.h>               // for the motors control
#include <nav_msgs/msg/odometry.h>                 // for pose publishing
#include <rosgraph_msgs/msg/clock.h>               // for clock publishing
#include <sensor_msgs/msg/battery_state.h>         // for the current and voltage battery
#include <sensor_msgs/msg/temperature.h>           // for the temperature sensors

#define RCCHECK(fn)                                                                \
  {                                                                                \
    rcl_ret_t temp_rc = fn;                                                        \
    if ((temp_rc != RCL_RET_OK)) {                                                 \
      printf("Failed status on line %d: %d. Aborting.\n", __LINE__, (int)temp_rc); \
      __asm__("BKPT");                                                             \
      vTaskDelete(NULL);                                                           \
    }                                                                              \
  }

static volatile uint32_t error_count;
void temp_break() {
  __asm__("BKPT");
  error_count++;
}

//
// Private functions
//
rcl_ret_t send_diagnostic(struct timespec *ts);

bool cubemx_transport_open(struct uxrCustomTransport *transport);
bool cubemx_transport_close(struct uxrCustomTransport *transport);
size_t cubemx_transport_write(struct uxrCustomTransport *transport, const uint8_t *buf, size_t len,
                              uint8_t *err);
size_t cubemx_transport_read(struct uxrCustomTransport *transport, uint8_t *buf, size_t len, int timeout,
                             uint8_t *err);

void *microros_allocate(size_t size, void *state);
void microros_deallocate(void *pointer, void *state);
void *microros_reallocate(void *pointer, size_t size, void *state);
void *microros_zero_allocate(size_t number_of_elements, size_t size_of_element, void *state);

// extern int clock_gettime( int clock_id, struct timespec * tp );
extern void UTILS_NanosecondsToTimespec(int64_t llSource, struct timespec *const pxDestination);

extern UART_HandleTypeDef huart3;

/* Definitions for encoderMutex */
extern osMutexId_t encoderMutexHandle;

/* Definitions for encoderMutex */
extern osMutexId_t odometryMutexHandle;

/* Definitions for imuMutex */
extern osMutexId_t imuMutexHandle;

/* Definitions for ultrassonicMutex */
extern osMutexId_t ultrassonicMutexHandle;

/* Definitions for llaserMutex */
extern osMutexId_t laserMutexHandle;

/* Definitions for batteryStatusMutex */
extern osMutexId_t batteryStatusMutexHandle;

/* Definitions for TemperatureMutex */
extern osMutexId_t temperatureMutexHandle;

/* Definitions for statusMutex */
extern osMutexId_t statusMutexHandle;

/* Definitions for ROSCmdMutex */
extern osMutexId_t ROSCmdMutexHandle;

/* Publishers declarations */
rcl_publisher_t joint_state_pub;
rcl_publisher_t imu_pub;
rcl_publisher_t range_front_pub;
rcl_publisher_t range_left_pub;
rcl_publisher_t range_right_pub;
rcl_publisher_t range_back_pub;
// rcl_publisher_t laser_scan_pub;
rcl_publisher_t range_front_left_pub;
rcl_publisher_t range_front_right_pub;
rcl_publisher_t range_left_left_pub;
rcl_publisher_t range_left_right_pub;
rcl_publisher_t range_right_left_pub;
rcl_publisher_t range_right_right_pub;
rcl_publisher_t range_back_left_pub;
rcl_publisher_t range_back_right_pub;
rcl_publisher_t battery_state_pub;
rcl_publisher_t temperature_air_pub;
rcl_publisher_t temperature_battery_pub;
rcl_publisher_t temperature_left_motor_pub;
rcl_publisher_t temperature_right_motor_pub;
rcl_publisher_t diagnostic_array_pub;
rcl_publisher_t clock_pub;
rcl_publisher_t odometry_pub;

/* Subscriber declaration */
rcl_subscription_t cmd_vel_sub;

/* ROS timer declaration */
rcl_timer_t timer;

/* Messages declaration */
sensor_msgs__msg__JointState joint_state_msg;
sensor_msgs__msg__Imu imu_msg;
sensor_msgs__msg__Range range_front_msg;
sensor_msgs__msg__Range range_left_msg;
sensor_msgs__msg__Range range_right_msg;
sensor_msgs__msg__Range range_back_msg;
// sensor_msgs__msg__LaserScan  laser_scan_msg;
sensor_msgs__msg__Range range_front_left_msg;
sensor_msgs__msg__Range range_front_right_msg;
sensor_msgs__msg__Range range_left_left_msg;
sensor_msgs__msg__Range range_left_right_msg;
sensor_msgs__msg__Range range_right_left_msg;
sensor_msgs__msg__Range range_right_right_msg;
sensor_msgs__msg__Range range_back_left_msg;
sensor_msgs__msg__Range range_back_right_msg;
sensor_msgs__msg__BatteryState battery_state_msg;
sensor_msgs__msg__Temperature__Sequence temperature_msg;
diagnostic_msgs__msg__DiagnosticArray diagnostic_array_msg;
geometry_msgs__msg__Twist cmd_vel_msg;
rosgraph_msgs__msg__Clock clock_msg;
nav_msgs__msg__Odometry odometry_msg;

/* Message ID */
long seq_no = 0;

/* Global structs for data exchange */
extern commandStruct ROS_cmd;
extern statusMessageStruct status_message[4];

// extern encoderStruct encoder_struct;
// extern odometryStruct odometry_struct;
// extern imuStruct imu_struct;
// extern ultrassonicSensorsStruct ultrassonic_sensors_struct;
// extern laserSensorsStruct laser_sensors_struct;
// extern tempSensorsStruct temp_sensors_struct;
// extern batteryStruct battery_sctruct;
extern voltageCurrentStruct voltage_current_sctruct[12];
// extern motorsCurrentStruct motors_current;

/* Definitions for SystemControllerTask */
extern osThreadId_t SystemControllerTaskHandle;

// Jetson status
extern unsigned char ucJetsonConnectedFlag;

extern float TEST_LEFT_MOTOR_CURRENT, TEST_RIGHT_MOTOR_CURRENT;

/* Function to allocate the messages */
void configure_msgs() {
  // Messages alocation area described in https://micro.ros.org/docs/tutorials/advanced/handling_type_memory/

  joint_state_msg.header.frame_id.capacity = 20;
  joint_state_msg.header.frame_id.data =
      (char *)pvPortMalloc(joint_state_msg.header.frame_id.capacity * sizeof(char));
  sprintf(joint_state_msg.header.frame_id.data, "%ld", seq_no);
  joint_state_msg.header.frame_id.size = strlen(joint_state_msg.header.frame_id.data);

  joint_state_msg.name.capacity = 2;
  joint_state_msg.name.data = (rosidl_runtime_c__String *)pvPortMalloc(joint_state_msg.name.capacity *
                                                                       sizeof(rosidl_runtime_c__String));
  joint_state_msg.name.size = 2;

  joint_state_msg.name.data[0].capacity = 20;
  joint_state_msg.name.data[0].data =
      (char *)pvPortMalloc(joint_state_msg.name.data[0].capacity * sizeof(char));
  strcpy(joint_state_msg.name.data[0].data, "Right_Motor_Whell_Joint");
  joint_state_msg.name.data[0].size = strlen(joint_state_msg.name.data[0].data);
  joint_state_msg.name.data[1].capacity = 20;
  joint_state_msg.name.data[1].data =
      (char *)pvPortMalloc(joint_state_msg.name.data[1].capacity * sizeof(char));
  strcpy(joint_state_msg.name.data[1].data, "Left_Motor_Whell_Joint");
  joint_state_msg.name.data[1].size = strlen(joint_state_msg.name.data[1].data);
  joint_state_msg.name.size = 2;

  joint_state_msg.position.capacity = 2;
  joint_state_msg.position.data = (double *)pvPortMalloc(joint_state_msg.position.capacity * sizeof(double));
  joint_state_msg.position.data[0] = 0;
  joint_state_msg.position.data[1] = 0;
  joint_state_msg.position.size = 2;

  joint_state_msg.velocity.capacity = 2;
  joint_state_msg.velocity.data = (double *)pvPortMalloc(joint_state_msg.velocity.capacity * sizeof(double));
  joint_state_msg.velocity.data[0] = 0;
  joint_state_msg.velocity.data[1] = 0;
  joint_state_msg.velocity.size = 2;

  // NOT USED: not requiring allocation
  // joint_state_msg.effort.capacity = 2;
  // joint_state_msg.effort.data = (double*) pvPortMalloc(joint_state_msg.effort.capacity * sizeof(double));
  // joint_state_msg.effort.data[0]=-1;
  // joint_state_msg.effort.data[1]=-1;
  // joint_state_msg.effort.size = 2;

  imu_msg.header.frame_id.capacity = 20;
  imu_msg.header.frame_id.data = (char *)pvPortMalloc(imu_msg.header.frame_id.capacity * sizeof(char));
  sprintf(imu_msg.header.frame_id.data, "%ld", seq_no);
  imu_msg.header.frame_id.size = strlen(imu_msg.header.frame_id.data);

  imu_msg.linear_acceleration_covariance[0] = IMU_LINEAR_ACCELARATION_COVARIANCE_0;
  imu_msg.linear_acceleration_covariance[1] = IMU_LINEAR_ACCELARATION_COVARIANCE_1;
  imu_msg.linear_acceleration_covariance[2] = IMU_LINEAR_ACCELARATION_COVARIANCE_2;
  imu_msg.linear_acceleration_covariance[3] = IMU_LINEAR_ACCELARATION_COVARIANCE_3;
  imu_msg.linear_acceleration_covariance[4] = IMU_LINEAR_ACCELARATION_COVARIANCE_4;
  imu_msg.linear_acceleration_covariance[5] = IMU_LINEAR_ACCELARATION_COVARIANCE_5;
  imu_msg.linear_acceleration_covariance[6] = IMU_LINEAR_ACCELARATION_COVARIANCE_6;
  imu_msg.linear_acceleration_covariance[7] = IMU_LINEAR_ACCELARATION_COVARIANCE_7;
  imu_msg.linear_acceleration_covariance[8] = IMU_LINEAR_ACCELARATION_COVARIANCE_8;

  imu_msg.angular_velocity_covariance[0] = IMU_ANGULAR_VELOCITY_COVARIANCE_0;
  imu_msg.angular_velocity_covariance[1] = IMU_ANGULAR_VELOCITY_COVARIANCE_1;
  imu_msg.angular_velocity_covariance[2] = IMU_ANGULAR_VELOCITY_COVARIANCE_2;
  imu_msg.angular_velocity_covariance[3] = IMU_ANGULAR_VELOCITY_COVARIANCE_3;
  imu_msg.angular_velocity_covariance[4] = IMU_ANGULAR_VELOCITY_COVARIANCE_4;
  imu_msg.angular_velocity_covariance[5] = IMU_ANGULAR_VELOCITY_COVARIANCE_5;
  imu_msg.angular_velocity_covariance[6] = IMU_ANGULAR_VELOCITY_COVARIANCE_6;
  imu_msg.angular_velocity_covariance[7] = IMU_ANGULAR_VELOCITY_COVARIANCE_7;
  imu_msg.angular_velocity_covariance[8] = IMU_ANGULAR_VELOCITY_COVARIANCE_8;

  imu_msg.orientation_covariance[0] = IMU_ORIENTATION_COVARIANCE_0;
  imu_msg.orientation_covariance[1] = IMU_ORIENTATION_COVARIANCE_1;
  imu_msg.orientation_covariance[2] = IMU_ORIENTATION_COVARIANCE_2;
  imu_msg.orientation_covariance[3] = IMU_ORIENTATION_COVARIANCE_3;
  imu_msg.orientation_covariance[4] = IMU_ORIENTATION_COVARIANCE_4;
  imu_msg.orientation_covariance[5] = IMU_ORIENTATION_COVARIANCE_5;
  imu_msg.orientation_covariance[6] = IMU_ORIENTATION_COVARIANCE_6;
  imu_msg.orientation_covariance[7] = IMU_ORIENTATION_COVARIANCE_7;
  imu_msg.orientation_covariance[8] = IMU_ORIENTATION_COVARIANCE_8;

  range_front_msg.header.frame_id.capacity = 40;
  range_front_msg.header.frame_id.data =
      (char *)pvPortMalloc(range_front_msg.header.frame_id.capacity * sizeof(char));
  sprintf(range_front_msg.header.frame_id.data, "Front_Ultrasonic_Sensor_Link");
  range_front_msg.header.frame_id.size = strlen(range_front_msg.header.frame_id.data);

  range_front_msg.field_of_view = ULTRASSOUND_FIELD_OF_VIEW;
  range_front_msg.min_range = ULTRASSOUND_MIN_RANGE;
  range_front_msg.max_range = ULTRASSOUND_MAX_RANGE;
  range_front_msg.radiation_type = sensor_msgs__msg__Range__ULTRASOUND;

  range_left_msg.header.frame_id.capacity = 40;
  range_left_msg.header.frame_id.data =
      (char *)pvPortMalloc(range_left_msg.header.frame_id.capacity * sizeof(char));
  sprintf(range_left_msg.header.frame_id.data, "Left_Side_Ultrasonic_Sensor_Link");
  range_left_msg.header.frame_id.size = strlen(range_left_msg.header.frame_id.data);

  range_left_msg.field_of_view = ULTRASSOUND_FIELD_OF_VIEW;
  range_left_msg.min_range = ULTRASSOUND_MIN_RANGE;
  range_left_msg.max_range = ULTRASSOUND_MAX_RANGE;
  range_left_msg.radiation_type = sensor_msgs__msg__Range__ULTRASOUND;

  range_right_msg.header.frame_id.capacity = 40;
  range_right_msg.header.frame_id.data =
      (char *)pvPortMalloc(range_right_msg.header.frame_id.capacity * sizeof(char));
  sprintf(range_right_msg.header.frame_id.data, "Right_Side_Ultrasonic_Sensor_Link");
  range_right_msg.header.frame_id.size = strlen(range_right_msg.header.frame_id.data);

  range_right_msg.field_of_view = ULTRASSOUND_FIELD_OF_VIEW;
  range_right_msg.min_range = ULTRASSOUND_MIN_RANGE;
  range_right_msg.max_range = ULTRASSOUND_MAX_RANGE;
  range_right_msg.radiation_type = sensor_msgs__msg__Range__ULTRASOUND;

  range_back_msg.header.frame_id.capacity = 40;
  range_back_msg.header.frame_id.data =
      (char *)pvPortMalloc(range_back_msg.header.frame_id.capacity * sizeof(char));
  sprintf(range_back_msg.header.frame_id.data, "Botton_Ultrasonic_Sensor_Link");
  range_back_msg.header.frame_id.size = strlen(range_back_msg.header.frame_id.data);

  range_back_msg.field_of_view = ULTRASSOUND_FIELD_OF_VIEW;
  range_back_msg.min_range = ULTRASSOUND_MIN_RANGE;
  range_back_msg.max_range = ULTRASSOUND_MAX_RANGE;
  range_back_msg.radiation_type = sensor_msgs__msg__Range__ULTRASOUND;

  /*laser_scan_msg.header.frame_id.capacity = 20;
  laser_scan_msg.header.frame_id.data = (char*) pvPortMalloc(laser_scan_msg.header.frame_id.capacity  *
  sizeof(char)); sprintf(laser_scan_msg.header.frame_id.data, "%ld", seq_no);
  laser_scan_msg.header.frame_id.size = strlen(laser_scan_msg.header.frame_id.data);

          laser_scan_msg.ranges.capacity = 8;
          laser_scan_msg.ranges.data = (float*) pvPortMalloc(laser_scan_msg.ranges.capacity * sizeof(float));
          laser_scan_msg.ranges.data[0]=0.0;
          laser_scan_msg.ranges.data[1]=0.0;
          laser_scan_msg.ranges.data[2]=0.0;
          laser_scan_msg.ranges.data[3]=0.0;
          laser_scan_msg.ranges.data[4]=0.0;
          laser_scan_msg.ranges.data[5]=0.0;
          laser_scan_msg.ranges.data[6]=0.0;
          laser_scan_msg.ranges.data[7]=0.0;
          laser_scan_msg.ranges.size = 8;

          laser_scan_msg.intensities.capacity = 8;
          laser_scan_msg.intensities.data = (float*) pvPortMalloc(laser_scan_msg.intensities.capacity *
  sizeof(float)); laser_scan_msg.intensities.data[0]=0.0; laser_scan_msg.intensities.data[1]=0.0;
          laser_scan_msg.intensities.data[2]=0.0;
          laser_scan_msg.intensities.data[3]=0.0;
          laser_scan_msg.intensities.data[4]=0.0;
          laser_scan_msg.intensities.data[5]=0.0;
          laser_scan_msg.intensities.data[6]=0.0;
          laser_scan_msg.intensities.data[7]=0.0;
          laser_scan_msg.intensities.size = 8;*/

  range_front_left_msg.header.frame_id.capacity = 20;
  range_front_left_msg.header.frame_id.data =
      (char *)pvPortMalloc(range_front_left_msg.header.frame_id.capacity * sizeof(char));
  sprintf(range_front_left_msg.header.frame_id.data, "%ld", seq_no);
  range_front_left_msg.header.frame_id.size = strlen(range_front_left_msg.header.frame_id.data);

  range_front_left_msg.field_of_view = LASER_FIELD_OF_VIEW;
  range_front_left_msg.min_range = LASER_MIN_RANGE;
  range_front_left_msg.max_range = LASER_MAX_RANGE;
  range_front_left_msg.radiation_type = sensor_msgs__msg__Range__INFRARED;

  range_front_right_msg.header.frame_id.capacity = 20;
  range_front_right_msg.header.frame_id.data =
      (char *)pvPortMalloc(range_front_right_msg.header.frame_id.capacity * sizeof(char));
  sprintf(range_front_right_msg.header.frame_id.data, "%ld", seq_no);
  range_front_right_msg.header.frame_id.size = strlen(range_front_right_msg.header.frame_id.data);

  range_front_right_msg.field_of_view = LASER_FIELD_OF_VIEW;
  range_front_right_msg.min_range = LASER_MIN_RANGE;
  range_front_right_msg.max_range = LASER_MAX_RANGE;
  range_front_right_msg.radiation_type = sensor_msgs__msg__Range__INFRARED;

  range_left_left_msg.header.frame_id.capacity = 20;
  range_left_left_msg.header.frame_id.data =
      (char *)pvPortMalloc(range_left_left_msg.header.frame_id.capacity * sizeof(char));
  sprintf(range_left_left_msg.header.frame_id.data, "%ld", seq_no);
  range_left_left_msg.header.frame_id.size = strlen(range_left_left_msg.header.frame_id.data);

  range_left_left_msg.field_of_view = LASER_FIELD_OF_VIEW;
  range_left_left_msg.min_range = LASER_MIN_RANGE;
  range_left_left_msg.max_range = LASER_MAX_RANGE;
  range_left_left_msg.radiation_type = sensor_msgs__msg__Range__INFRARED;

  range_left_right_msg.header.frame_id.capacity = 20;
  range_left_right_msg.header.frame_id.data =
      (char *)pvPortMalloc(range_left_right_msg.header.frame_id.capacity * sizeof(char));
  sprintf(range_left_right_msg.header.frame_id.data, "%ld", seq_no);
  range_left_right_msg.header.frame_id.size = strlen(range_left_right_msg.header.frame_id.data);

  range_left_right_msg.field_of_view = LASER_FIELD_OF_VIEW;
  range_left_right_msg.min_range = LASER_MIN_RANGE;
  range_left_right_msg.max_range = LASER_MAX_RANGE;
  range_left_right_msg.radiation_type = sensor_msgs__msg__Range__INFRARED;

  range_right_left_msg.header.frame_id.capacity = 20;
  range_right_left_msg.header.frame_id.data =
      (char *)pvPortMalloc(range_right_left_msg.header.frame_id.capacity * sizeof(char));
  sprintf(range_right_left_msg.header.frame_id.data, "%ld", seq_no);
  range_right_left_msg.header.frame_id.size = strlen(range_right_left_msg.header.frame_id.data);

  range_right_left_msg.field_of_view = LASER_FIELD_OF_VIEW;
  range_right_left_msg.min_range = LASER_MIN_RANGE;
  range_right_left_msg.max_range = LASER_MAX_RANGE;
  range_right_left_msg.radiation_type = sensor_msgs__msg__Range__INFRARED;

  range_right_right_msg.header.frame_id.capacity = 20;
  range_right_right_msg.header.frame_id.data =
      (char *)pvPortMalloc(range_right_right_msg.header.frame_id.capacity * sizeof(char));
  sprintf(range_right_right_msg.header.frame_id.data, "%ld", seq_no);
  range_right_right_msg.header.frame_id.size = strlen(range_right_right_msg.header.frame_id.data);

  range_right_right_msg.field_of_view = LASER_FIELD_OF_VIEW;
  range_right_right_msg.min_range = LASER_MIN_RANGE;
  range_right_right_msg.max_range = LASER_MAX_RANGE;
  range_right_right_msg.radiation_type = sensor_msgs__msg__Range__INFRARED;

  range_back_left_msg.header.frame_id.capacity = 20;
  range_back_left_msg.header.frame_id.data =
      (char *)pvPortMalloc(range_back_left_msg.header.frame_id.capacity * sizeof(char));
  sprintf(range_back_left_msg.header.frame_id.data, "%ld", seq_no);
  range_back_left_msg.header.frame_id.size = strlen(range_back_left_msg.header.frame_id.data);

  range_back_left_msg.field_of_view = LASER_FIELD_OF_VIEW;
  range_back_left_msg.min_range = LASER_MIN_RANGE;
  range_back_left_msg.max_range = LASER_MAX_RANGE;
  range_back_left_msg.radiation_type = sensor_msgs__msg__Range__INFRARED;

  range_back_right_msg.header.frame_id.capacity = 20;
  range_back_right_msg.header.frame_id.data =
      (char *)pvPortMalloc(range_back_right_msg.header.frame_id.capacity * sizeof(char));
  sprintf(range_back_right_msg.header.frame_id.data, "%ld", seq_no);
  range_back_right_msg.header.frame_id.size = strlen(range_back_right_msg.header.frame_id.data);

  range_back_right_msg.field_of_view = LASER_FIELD_OF_VIEW;
  range_back_right_msg.min_range = LASER_MIN_RANGE;
  range_back_right_msg.max_range = LASER_MAX_RANGE;
  range_back_right_msg.radiation_type = sensor_msgs__msg__Range__INFRARED;

  battery_state_msg.header.frame_id.capacity = 20;
  battery_state_msg.header.frame_id.data =
      (char *)pvPortMalloc(battery_state_msg.header.frame_id.capacity * sizeof(char));
  sprintf(battery_state_msg.header.frame_id.data, "%ld", seq_no);
  battery_state_msg.header.frame_id.size = strlen(battery_state_msg.header.frame_id.data);

  battery_state_msg.capacity = BATTERY_CAPACITY;

  temperature_msg.capacity = 4;
  temperature_msg.data = (sensor_msgs__msg__Temperature *)pvPortMalloc(temperature_msg.capacity *
                                                                       sizeof(sensor_msgs__msg__Temperature));
  temperature_msg.size = 4;

  temperature_msg.data[0].header.frame_id.capacity = 20;
  temperature_msg.data[0].header.frame_id.data =
      (char *)pvPortMalloc(temperature_msg.data[0].header.frame_id.capacity * sizeof(char));
  sprintf(temperature_msg.data[0].header.frame_id.data, "%ld", seq_no);
  temperature_msg.data[0].header.frame_id.size = strlen(temperature_msg.data[0].header.frame_id.data);

  temperature_msg.data[1].header.frame_id.capacity = 20;
  temperature_msg.data[1].header.frame_id.data =
      (char *)pvPortMalloc(temperature_msg.data[1].header.frame_id.capacity * sizeof(char));
  sprintf(temperature_msg.data[1].header.frame_id.data, "%ld", seq_no);
  temperature_msg.data[1].header.frame_id.size = strlen(temperature_msg.data[1].header.frame_id.data);

  temperature_msg.data[2].header.frame_id.capacity = 20;
  temperature_msg.data[2].header.frame_id.data =
      (char *)pvPortMalloc(temperature_msg.data[2].header.frame_id.capacity * sizeof(char));
  sprintf(temperature_msg.data[2].header.frame_id.data, "%ld", seq_no);
  temperature_msg.data[2].header.frame_id.size = strlen(temperature_msg.data[2].header.frame_id.data);

  temperature_msg.data[3].header.frame_id.capacity = 20;
  temperature_msg.data[3].header.frame_id.data =
      (char *)pvPortMalloc(temperature_msg.data[3].header.frame_id.capacity * sizeof(char));
  sprintf(temperature_msg.data[3].header.frame_id.data, "%ld", seq_no);
  temperature_msg.data[3].header.frame_id.size = strlen(temperature_msg.data[3].header.frame_id.data);

  diagnostic_array_msg.header.frame_id.capacity = 20;
  diagnostic_array_msg.header.frame_id.data =
      (char *)pvPortMalloc(diagnostic_array_msg.header.frame_id.capacity * sizeof(char));
  sprintf(diagnostic_array_msg.header.frame_id.data, "%ld", seq_no);
  diagnostic_array_msg.header.frame_id.size = strlen(diagnostic_array_msg.header.frame_id.data);

  INIT_BUFFER_LIKE(diagnostic_array_msg.status, 4);
  diagnostic_array_msg.status.size = 4;
  // diagnostic_array_msg.status.capacity = 4;
  // diagnostic_array_msg.status.data = pvPortMalloc(sizeof(*diagnostic_array_msg.status.data) *
  // diagnostic_array_msg.status.capacity);

  // TODO These are not actualy being used for now
  INIT_STRING_LIKE(diagnostic_array_msg.status.data[0].name, 23, "Sistema de Aquisição");
  INIT_STRING_LIKE(diagnostic_array_msg.status.data[0].message, 45,
                   "Sistema de Aquisição iniciado corretamente");
  INIT_STRING_LIKE(diagnostic_array_msg.status.data[0].hardware_id, 3, "00");
  INIT_BUFFER_LIKE(diagnostic_array_msg.status.data[0].values, 16);

  INIT_STRING_LIKE(diagnostic_array_msg.status.data[1].name, 8, "Motores");
  INIT_STRING_LIKE(diagnostic_array_msg.status.data[1].message, 31, "Motores iniciados corretamente");
  INIT_STRING_LIKE(diagnostic_array_msg.status.data[1].hardware_id, 3, "01");
  INIT_BUFFER_LIKE(diagnostic_array_msg.status.data[1].values, 8);

  INIT_STRING_LIKE(diagnostic_array_msg.status.data[2].name, 9, "Sensores");
  INIT_STRING_LIKE(diagnostic_array_msg.status.data[2].message, 32, "Sensores iniciados corretamente");
  INIT_STRING_LIKE(diagnostic_array_msg.status.data[2].hardware_id, 3, "02");
  INIT_BUFFER_LIKE(diagnostic_array_msg.status.data[2].values, 8);

  INIT_STRING_LIKE(diagnostic_array_msg.status.data[3].name, 8, "Bateria");
  INIT_STRING_LIKE(diagnostic_array_msg.status.data[3].message, 30, "Bateria iniciada corretamente");
  INIT_STRING_LIKE(diagnostic_array_msg.status.data[3].hardware_id, 3, "03");
  INIT_BUFFER_LIKE(diagnostic_array_msg.status.data[3].values, 8);

  clock_msg.clock.nanosec = 0.0;
  clock_msg.clock.sec = 0.0;

  // This represents an estimate of a position and velocity in free space.
  // The pose in this message should be specified in the coordinate frame given by header.frame_id.
  // The twist in this message should be specified in the coordinate frame given by the child_frame_id
  odometry_msg.header.frame_id.capacity = 20;
  odometry_msg.header.frame_id.data =
      (char *)pvPortMalloc(odometry_msg.header.frame_id.capacity * sizeof(char));
  sprintf(odometry_msg.header.frame_id.data, "CORDINATE FRAME ID");
  odometry_msg.header.frame_id.size = strlen(odometry_msg.header.frame_id.data);

  odometry_msg.child_frame_id.capacity = 20;
  odometry_msg.child_frame_id.data =
      (char *)pvPortMalloc(odometry_msg.child_frame_id.capacity * sizeof(char));
  sprintf(odometry_msg.child_frame_id.data, "CORDINATE FRAME ID");
  odometry_msg.child_frame_id.size = strlen(odometry_msg.child_frame_id.data);
}

static bool first_time = true;
static monitor_id_t monitor_id;

static enum mpmc_error_t mpmc_error;
static mpmc_bitfield encoder_mpmc_bitfield;
static mpmc_bitfield laser_mpmc_bitfield;
static mpmc_bitfield temp_sensors_mpmc_bitfield;
static mpmc_bitfield ultrassonic_sensors_mpmc_bitfield;

/* Callback function called periodically. Execute the publishers */
void timer_callback(rcl_timer_t *timer, int64_t last_call_time) {
  // parameter not used */
  RCLC_UNUSED(last_call_time);

  if (first_time) {
    first_time = false;
    monitor_id = subscribe(ms_to_ticks(PUBLISHER_PERIOD_MS));

    //   TODO move this to a better place
    assert(mpmc_register_for_notification(&encoder_mpmc, &encoder_mpmc_bitfield) == MPMC_OK);
    assert(mpmc_register_for_notification(&laser_mpmc, &laser_mpmc_bitfield) == MPMC_OK);
    assert(mpmc_register_for_notification(&temp_sensors_mpmc, &temp_sensors_mpmc_bitfield) == MPMC_OK);
    assert(mpmc_register_for_notification(&ultrassonic_sensors_mpmc, &ultrassonic_sensors_mpmc_bitfield) ==
           MPMC_OK);
  }

  loop_start(monitor_id);

  if (timer != NULL) {
    // Blink the LED1 (yellow) for debugging
    HAL_GPIO_TogglePin(LD1_GPIO_Port, LD1_Pin);

    // Fill the message timestamp
    struct timespec ts;
    int64_t time_ns;

    // time sync
    if (rmw_uros_sync_session(1000) != RMW_RET_OK) printf("Error on time sync (line %d)\n", __LINE__);

    time_ns = rmw_uros_epoch_nanos() + 6500000;
    UTILS_NanosecondsToTimespec(time_ns, &ts);
    // clock_gettime(CLOCK_REALTIME, &ts);

    clock_msg.clock.sec = ts.tv_sec;
    clock_msg.clock.nanosec = ts.tv_nsec;

    // Publish clock
    rcl_ret_t ret_clock = rcl_publish(&clock_pub, &clock_msg, NULL);
    if (ret_clock != RCL_RET_OK) {
      printf("Error publishing clock (line %d)\n", __LINE__);
      temp_break();
    }

    // Check if encoders are being updated

    encoderStruct *encoders = NULL;
    mpmc_error = mpmc_read_start(&encoder_mpmc, encoder_mpmc_bitfield, 0, (void **)&encoders);
    if (mpmc_error == MPMC_OK) {
      // Create the Header
      joint_state_msg.header.stamp.sec = ts.tv_sec;
      joint_state_msg.header.stamp.nanosec = ts.tv_nsec;

      // sprintf(joint_state_msg.header.frame_id.data, "%ld", seq_no);
      // joint_state_msg.header.frame_id.size = strlen(joint_state_msg.header.frame_id.data);

      joint_state_msg.position.data[1] = encoders->positionLeft;
      joint_state_msg.position.data[0] = encoders->positionRight;
      joint_state_msg.velocity.data[1] = encoders->velocityLeft;
      joint_state_msg.velocity.data[0] = encoders->velocityRight;
      // joint_state_msg.effort.data[0] = -1;
      // joint_state_msg.effort.data[1] = -1;

      // Publish the message
      rcl_ret_t ret = rcl_publish(&joint_state_pub, &joint_state_msg, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing joint_state (line %d)\n", __LINE__);
        temp_break();
      }
      mpmc_read_end(&encoder_mpmc);
    }

    // Check if encoders are being updated
    osSemaphoreAcquire(odometryMutexHandle, osWaitForever);

    if (!odometry_struct.sent) {
      // Register that the message was sent
      odometry_struct.sent = 1;

      // Create the Header
      odometry_msg.header.stamp.sec = ts.tv_sec;
      odometry_msg.header.stamp.nanosec = ts.tv_nsec;

      // sprintf(odometry_msg.header.frame_id.data, "%ld", seq_no);
      // odometry_msg.header.frame_id.size = strlen(odometry_msg.header.frame_id.data);

      odometry_msg.pose.pose.position.x = odometry_struct.position[0];
      odometry_msg.pose.pose.position.y = odometry_struct.position[1];
      odometry_msg.pose.pose.position.z = odometry_struct.position[2];
      odometry_msg.pose.pose.orientation.x = odometry_struct.orientation[0];
      odometry_msg.pose.pose.orientation.y = odometry_struct.orientation[1];
      odometry_msg.pose.pose.orientation.z = odometry_struct.orientation[2];
      odometry_msg.pose.pose.orientation.w = odometry_struct.orientation[3];
      odometry_msg.twist.twist.linear.x = odometry_struct.velocityPosition[0];
      odometry_msg.twist.twist.linear.y = odometry_struct.velocityPosition[1];
      odometry_msg.twist.twist.linear.z = odometry_struct.velocityPosition[2];
      odometry_msg.twist.twist.angular.x = odometry_struct.velocityOrientation[0];
      odometry_msg.twist.twist.angular.y = odometry_struct.velocityOrientation[1];
      odometry_msg.twist.twist.angular.z = odometry_struct.velocityOrientation[2];

      // Release mutex
      osSemaphoreRelease(odometryMutexHandle);

      // Publish the message
      //			rcl_ret_t ret = rcl_publish(&odometry_pub, &odometry_msg,
      // NULL); 			if (ret != RCL_RET_OK)
      //			{
      //			  printf("Error publishing odometry (line %d)\n", __LINE__);
      //                          temp_break();
      //                        }
    } else {
      // Release mutex
      osSemaphoreRelease(odometryMutexHandle);
    }

    // Check if imu is being updated
    osMutexAcquire(imuMutexHandle, osWaitForever);
    if (!imu_struct.sent) {
      // Register that the message was sent
      imu_struct.sent = 1;

      // Create the Header
      imu_msg.header.stamp.sec = ts.tv_sec;
      imu_msg.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(imu_msg.header.frame_id.data, "%ld", seq_no);
      // imu_msg.header.frame_id.size = strlen(imu_msg.header.frame_id.data);

      imu_msg.linear_acceleration.x = imu_struct.linearAcceleration[0];
      imu_msg.linear_acceleration.y = imu_struct.linearAcceleration[1];
      imu_msg.linear_acceleration.z = imu_struct.linearAcceleration[2];

      imu_msg.angular_velocity.x = imu_struct.angularVelocity[0];
      imu_msg.angular_velocity.y = imu_struct.angularVelocity[1];
      imu_msg.angular_velocity.z = imu_struct.angularVelocity[2];

      imu_msg.orientation.w = imu_struct.orientation[0];
      imu_msg.orientation.x = imu_struct.orientation[1];
      imu_msg.orientation.y = imu_struct.orientation[2];
      imu_msg.orientation.z = imu_struct.orientation[3];

      // Release mutex
      osMutexRelease(imuMutexHandle);

      // Publish the message
      rcl_ret_t ret = rcl_publish(&imu_pub, &imu_msg, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing joint_state (line %d)\n", __LINE__);
        temp_break();
      }
    } else {
      // Release mutex
      osMutexRelease(imuMutexHandle);
    }

    // Check if ultrassonics are being updated
    ultrassonicSensorsStruct *ultrassonic_sensors;
    if (mpmc_read_start(&ultrassonic_sensors_mpmc, ultrassonic_sensors_mpmc_bitfield, 0,
                        (void **)&ultrassonic_sensors) == MPMC_OK) {
      // Create the Header
      range_front_msg.header.stamp.sec = ts.tv_sec;
      range_front_msg.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(range_front_msg.header.frame_id.data, "%ld", seq_no);
      // range_front_msg.header.frame_id.size = strlen(range_front_msg.header.frame_id.data);
      range_front_msg.range = ultrassonic_sensors->ultrassonicSensors[0];

      // Create the Header
      range_left_msg.header.stamp.sec = ts.tv_sec;
      range_left_msg.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(range_left_msg.header.frame_id.data, "%ld", seq_no);
      // range_left_msg.header.frame_id.size = strlen(range_left_msg.header.frame_id.data);
      range_left_msg.range = ultrassonic_sensors->ultrassonicSensors[1];

      // Create the Header
      range_right_msg.header.stamp.sec = ts.tv_sec;
      range_right_msg.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(range_right_msg.header.frame_id.data, "%ld", seq_no);
      // range_right_msg.header.frame_id.size = strlen(range_right_msg.header.frame_id.data);
      range_right_msg.range = ultrassonic_sensors->ultrassonicSensors[2];

      // Create the Header
      range_back_msg.header.stamp.sec = ts.tv_sec;
      range_back_msg.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(range_back_msg.header.frame_id.data, "%ld", seq_no);
      // range_back_msg.header.frame_id.size = strlen(range_back_msg.header.frame_id.data);
      range_back_msg.range = ultrassonic_sensors->ultrassonicSensors[3];

      // Publish the message
      rcl_ret_t ret = rcl_publish(&range_front_pub, &range_front_msg, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing joint_state (line %d)\n", __LINE__);
        temp_break();
      }
      ret = rcl_publish(&range_left_pub, &range_left_msg, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing joint_state (line %d)\n", __LINE__);
        temp_break();
      }
      ret = rcl_publish(&range_right_pub, &range_right_msg, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing joint_state (line %d)\n", __LINE__);
        temp_break();
      }
      ret = rcl_publish(&range_back_pub, &range_back_msg, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing joint_state (line %d)\n", __LINE__);
        temp_break();
      }
      mpmc_read_end(&ultrassonic_sensors_mpmc);
    }

    // Check if lasers are being updated
    laserSensorsStruct *laser_sensors;
    if (mpmc_read_start(&laser_mpmc, laser_mpmc_bitfield, 0, (void **)&laser_sensors) == MPMC_OK) {
      // Register that the message was sent
      laser_sensors->sent = 1;

      // Create the Header
      // laser_scan_msg.header.stamp.sec = ts.tv_sec;
      // laser_scan_msg.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(laser_scan_msg.header.frame_id.data, "%ld", seq_no);
      // laser_scan_msg.header.frame_id.size = strlen(laser_scan_msg.header.frame_id.data);

      // Create the Header
      range_front_left_msg.header.stamp.sec = ts.tv_sec;
      range_front_left_msg.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(range_front_left_msg.header.frame_id.data, "%ld", seq_no);
      // range_front_left_msg.header.frame_id.size = strlen(range_front_left_msg.header.frame_id.data);
      range_front_left_msg.range = laser_sensors->laserSensors[0];

      // Create the Header
      range_front_right_msg.header.stamp.sec = ts.tv_sec;
      range_front_right_msg.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(range_front_right_msg.header.frame_id.data, "%ld", seq_no);
      // range_front_right_msg.header.frame_id.size = strlen(range_front_right_msg.header.frame_id.data);
      range_front_right_msg.range = laser_sensors->laserSensors[1];

      // Create the Header
      range_left_left_msg.header.stamp.sec = ts.tv_sec;
      range_left_left_msg.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(range_left_left_msg.header.frame_id.data, "%ld", seq_no);
      // range_left_left_msg.header.frame_id.size = strlen(range_left_left_msg.header.frame_id.data);
      range_left_left_msg.range = laser_sensors->laserSensors[2];

      // Create the Header
      range_left_right_msg.header.stamp.sec = ts.tv_sec;
      range_left_right_msg.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(range_left_right_msg.header.frame_id.data, "%ld", seq_no);
      // range_left_right_msg.header.frame_id.size = strlen(range_left_right_msg.header.frame_id.data);
      range_left_right_msg.range = laser_sensors->laserSensors[3];

      // Create the Header
      range_right_left_msg.header.stamp.sec = ts.tv_sec;
      range_right_left_msg.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(range_right_left_msg.header.frame_id.data, "%ld", seq_no);
      // range_right_left_msg.header.frame_id.size = strlen(range_front_right_msg.header.frame_id.data);
      range_right_left_msg.range = laser_sensors->laserSensors[4];

      // Create the Header
      range_right_right_msg.header.stamp.sec = ts.tv_sec;
      range_right_right_msg.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(range_right_right_msg.header.frame_id.data, "%ld", seq_no);
      // range_right_right_msg.header.frame_id.size = strlen(range_right_right_msg.header.frame_id.data);
      range_right_right_msg.range = laser_sensors->laserSensors[5];

      // Create the Header
      range_back_left_msg.header.stamp.sec = ts.tv_sec;
      range_back_left_msg.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(range_back_left_msg.header.frame_id.data, "%ld", seq_no);
      // range_back_left_msg.header.frame_id.size = strlen(range_back_left_msg.header.frame_id.data);
      range_back_left_msg.range = laser_sensors->laserSensors[6];

      // Create the Header
      range_back_right_msg.header.stamp.sec = ts.tv_sec;
      range_back_right_msg.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(range_back_right_msg.header.frame_id.data, "%ld", seq_no);
      // range_back_right_msg.header.frame_id.size = strlen(range_back_right_msg.header.frame_id.data);
      range_back_right_msg.range = laser_sensors->laserSensors[7];

      // Publish the message
      rcl_ret_t ret = rcl_publish(&range_front_left_pub, &range_front_left_msg, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing joint_state (line %d)\n", __LINE__);
        temp_break();
      }
      ret = rcl_publish(&range_front_right_pub, &range_front_right_msg, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing joint_state (line %d)\n", __LINE__);
        temp_break();
      }
      ret = rcl_publish(&range_left_left_pub, &range_left_left_msg, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing joint_state (line %d)\n", __LINE__);
        temp_break();
      }
      ret = rcl_publish(&range_left_right_pub, &range_left_right_msg, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing joint_state (line %d)\n", __LINE__);
        temp_break();
      }
      ret = rcl_publish(&range_right_left_pub, &range_right_left_msg, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing joint_state (line %d)\n", __LINE__);
        temp_break();
      }
      ret = rcl_publish(&range_right_right_pub, &range_right_right_msg, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing joint_state (line %d)\n", __LINE__);
        temp_break();
      }
      ret = rcl_publish(&range_back_left_pub, &range_back_left_msg, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing joint_state (line %d)\n", __LINE__);
        temp_break();
      }
      ret = rcl_publish(&range_back_right_pub, &range_back_right_msg, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing joint_state (line %d)\n", __LINE__);
        temp_break();
      }
      mpmc_read_end(&laser_mpmc);
    }

    // Check if battery is being updated
    osMutexAcquire(batteryStatusMutexHandle, osWaitForever);
    if (!battery_sctruct.sent) {
      // Register that the message was sent
      battery_sctruct.sent = 1;

      // Create the Header
      battery_state_msg.header.stamp.sec = ts.tv_sec;
      battery_state_msg.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(battery_state_msg.header.frame_id.data, "%ld", seq_no);
      // battery_state_msg.header.frame_id.size = strlen(battery_state_msg.header.frame_id.data);

      battery_state_msg.current = battery_sctruct.dCurrent;
      battery_state_msg.voltage = battery_sctruct.dVoltage;
      battery_state_msg.charge = battery_sctruct.dCharge;
      battery_state_msg.percentage = battery_sctruct.dPercentage;

      // Release mutex
      osMutexRelease(batteryStatusMutexHandle);

      // Publish the message
      rcl_ret_t ret = rcl_publish(&battery_state_pub, &battery_state_msg, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing battery state(line %d)\n", __LINE__);
        temp_break();
      }
    } else {
      // Release mutex
      osMutexRelease(batteryStatusMutexHandle);
    }

    tempSensorsStruct *temp_sensors;
    if (mpmc_read_start(&temp_sensors_mpmc, temp_sensors_mpmc_bitfield, 0, (void **)&temp_sensors) ==
        MPMC_OK) {
      // Create the Header
      temperature_msg.data[0].header.stamp.sec = ts.tv_sec;
      temperature_msg.data[0].header.stamp.nanosec = ts.tv_nsec;
      // sprintf(temperature_msg.data[0].header.frame_id.data, "%ld", seq_no);
      // temperature_msg.data[0].header.frame_id.size = strlen(temperature_msg.header.frame_id.data);

      temperature_msg.data[0].temperature = temp_sensors->tempAir;

      // Create the Header
      temperature_msg.data[1].header.stamp.sec = ts.tv_sec;
      temperature_msg.data[1].header.stamp.nanosec = ts.tv_nsec;
      // sprintf(temperature_msg.data[1].header.frame_id.data, "%ld", seq_no);
      // temperature_msg.data[1].header.frame_id.size = strlen(temperature_msg.header.frame_id.data);

      temperature_msg.data[1].temperature = temp_sensors->tempBattery;

      // Create the Header
      temperature_msg.data[2].header.stamp.sec = ts.tv_sec;
      temperature_msg.data[2].header.stamp.nanosec = ts.tv_nsec;
      // sprintf(temperature_msg.data[2].header.frame_id.data, "%ld", seq_no);
      // temperature_msg.data[2].header.frame_id.size = strlen(temperature_msg.header.frame_id.data);

      // temperature_msg.data[2].temperature = temp_sensors->tempLeftMotor;
      temperature_msg.data[2].temperature = TEST_LEFT_MOTOR_CURRENT;

      // Create the Header
      temperature_msg.data[3].header.stamp.sec = ts.tv_sec;
      temperature_msg.data[3].header.stamp.nanosec = ts.tv_nsec;
      // sprintf(temperature_msg.data[3].header.frame_id.data, "%ld", seq_no);
      // temperature_msg.data[3].header.frame_id.size = strlen(temperature_msg.header.frame_id.data);

      // temperature_msg.data[3].temperature = temp_sensors->tempRightMotor;
      temperature_msg.data[3].temperature = TEST_RIGHT_MOTOR_CURRENT;

      // Publish the message
      rcl_ret_t ret = rcl_publish(&temperature_air_pub, &temperature_msg.data[0], NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing air temperature (line %d)\n", __LINE__);
        temp_break();
      }
      ret = rcl_publish(&temperature_battery_pub, &temperature_msg.data[1], NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing battery temperature (line %d)\n", __LINE__);
        temp_break();
      }
      ret = rcl_publish(&temperature_left_motor_pub, &temperature_msg.data[2], NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing left motor temperature (line %d)\n", __LINE__);
        temp_break();
      }
      ret = rcl_publish(&temperature_right_motor_pub, &temperature_msg.data[3], NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing right motor temperature (line %d)\n", __LINE__);
        temp_break();
      }
    }

    mpmc_read_end(&temp_sensors_mpmc);

    // Acquire the mutex
    osMutexAcquire(statusMutexHandle, osWaitForever);
    if (!status_message[0].sent) {
      status_message[0].sent = 1;
      // TODO: Publish the diagnostic_array_msg
      // Release the mutex
      osMutexRelease(statusMutexHandle);
    } else {
      // Release the mutex
      osMutexRelease(statusMutexHandle);
    }

    // Acquire the mutex
    osMutexAcquire(statusMutexHandle, osWaitForever);
    if (!status_message[1].sent) {
      status_message[1].sent = 1;
      // TODO: Publish the diagnostic_array_msg
      // Release the mutex
      osMutexRelease(statusMutexHandle);
    } else {
      // Release the mutex
      osMutexRelease(statusMutexHandle);
    }

    // Acquire the mutex
    osMutexAcquire(statusMutexHandle, osWaitForever);
    if (!status_message[2].sent) {
      status_message[2].sent = 1;
      // TODO: Publish the diagnostic_array_msg
      // Release the mutex
      osMutexRelease(statusMutexHandle);
    } else {
      // Release the mutex
      osMutexRelease(statusMutexHandle);
    }

    // Acquire the mutex
    osMutexAcquire(statusMutexHandle, osWaitForever);
    if (!status_message[3].sent) {
      status_message[3].sent = 1;
      // TODO: Publish the diagnostic_array_msg
      // Release the mutex
      osMutexRelease(statusMutexHandle);
    } else {
      // Release the mutex
      osMutexRelease(statusMutexHandle);
    }

    if (send_diagnostic(&ts) != RCL_RET_OK) {
      printf("Failure in sending diagnostics");
      temp_break();
    }

    // Increment the sensor message ID/counter
    // seq_no++;
  }
  loop_end(monitor_id);
}

void cmd_vel_callback(const void *msgin) {
  commandStruct temp_cmd;

  double leftWheelVelocity, rightWheelVelocity;
  const geometry_msgs__msg__Twist *cmd_vel_msg;

  ucJetsonConnectedFlag = CONECTED;

  if (msgin != NULL) {
    // Blink the LED2 (orange) for debugging
    HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);

    cmd_vel_msg = (const geometry_msgs__msg__Twist *)msgin;

    // If all xyz angular and linear velocities are equals to zero reset the motor
    if (cmd_vel_msg->linear.x == 100 && cmd_vel_msg->linear.y == 100 && cmd_vel_msg->linear.z == 100 &&
        cmd_vel_msg->angular.x == 100 && cmd_vel_msg->angular.y == 100 && cmd_vel_msg->angular.z == 100) {
      temp_break();
    }

    // Robot's inverse kinematic model
    // leftWheelVelocity = (cmd_vel_msg->linear.x);
    // rightWheelVelocity = (cmd_vel_msg->linear.x);

    // leftWheelVelocity = ((cmd_vel_msg->linear.x / WHEELS_RADIUS) - ((cmd_vel_msg->angular.z *
    // WHEELS_DISTANCE/2)/WHEELS_RADIUS)); rightWheelVelocity = ((cmd_vel_msg->linear.x / WHEELS_RADIUS) +
    // ((cmd_vel_msg->angular.z * WHEELS_DISTANCE/2)/WHEELS_RADIUS));

    leftWheelVelocity =
        (cmd_vel_msg->linear.x - (WHEELS_DISTANCE / 2) * cmd_vel_msg->angular.z) / LEFT_WHEEL_RADIUS;
    rightWheelVelocity =
        (cmd_vel_msg->linear.x + (WHEELS_DISTANCE / 2) * cmd_vel_msg->angular.z) / RIGHT_WHEEL_RADIUS;

    temp_cmd.leftWheel = leftWheelVelocity;
    temp_cmd.rightWheel = rightWheelVelocity;
    temp_cmd.read = NOT_READ;

    // Acquire mutex
    osMutexAcquire(ROSCmdMutexHandle, osWaitForever);
    // Update the command
    ROS_cmd = temp_cmd;
    // Release mutex
    osMutexRelease(ROSCmdMutexHandle);

    // Send a ThreadFlag to System controller to sinalize that a new ROS command is available
    osThreadFlagsSet(SystemControllerTaskHandle, SYSTEM_CONTROLLER_FLAG_ROS_CMD);
  }
}

void microrosInit(void) {
  /* USER CODE BEGIN 5 */
  // micro-ROS configuration

  rmw_uros_set_custom_transport(true, (void *)&huart3, cubemx_transport_open, cubemx_transport_close,
                                cubemx_transport_write, cubemx_transport_read);

  rcl_allocator_t freeRTOS_allocator = rcutils_get_zero_initialized_allocator();
  freeRTOS_allocator.allocate = microros_allocate;
  freeRTOS_allocator.deallocate = microros_deallocate;
  freeRTOS_allocator.reallocate = microros_reallocate;
  freeRTOS_allocator.zero_allocate = microros_zero_allocate;

  if (!rcutils_set_default_allocator(&freeRTOS_allocator)) {
    printf("Error on default allocators (line %d)\n", __LINE__);
  }

  // micro-ROS app

  // With ROS_DOMAIN_ID NOT set
  /*rclc_support_t support;
  rcl_allocator_t allocator;
  rcl_node_t node;
  //std_msgs__msg__Header msg2;
  rclc_executor_t executor;

  allocator = rcl_get_default_allocator();

  //create init_options
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));

  // create node
  rclc_node_init_default(&node, "acquisition_system", "", &support);*/

  // For Galatic. With ROS_DOMAIN_ID set
  /*rclc_support_t support;
  rcl_allocator_t allocator;
  rcl_node_t node;
  rclc_executor_t executor;
  rcl_init_options_t init_options;
  size_t domain_id;

  allocator = rcl_get_default_allocator();
  init_options = rcl_get_zero_initialized_init_options();
  rcl_init_options_init(&init_options, allocator);

  domain_id = 25;
  if(rcl_init_options_set_domain_id(&init_options, domain_id) != RCL_RET_OK)
  {
          printf("Error on rcl_init_options_set_domain_id (line %d)\n", __LINE__);
  }

  // create init_options
  rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator);

  // create node
  rclc_node_init_default(&node, "acquisition_system", "", &support);*/

  // For Foxy. With ROS_DOMAIN_ID set
  rclc_support_t support;
  rcl_allocator_t allocator;
  rcl_node_t node;
  rclc_executor_t executor;
  rcl_init_options_t init_options;

  // wait for Jetson connection
  while (rmw_uros_ping_agent(500, 1) != RMW_RET_OK) {
    // Toogle the LED3 (red)
    // HAL_GPIO_TogglePin(LD3_GPIO_Port , LD3_Pin);
    osDelay(500);
  }
  // Turn off the LED3 (red)
  // HAL_GPIO_WritePin(LD3_GPIO_Port , LD3_Pin, 0);

  /*if (rmw_uros_ping_agent(100,1) == RMW_RET_OK)
  {
          temp_break();
  }*/

  allocator = rcl_get_default_allocator();
  init_options = rcl_get_zero_initialized_init_options();
  if (rcl_init_options_init(&init_options, allocator) != RCL_RET_OK) {
    printf("Error on rcl_init_options_init (line %d)\n", __LINE__);
  }
  if (rcl_init_options_set_domain_id(&init_options, 25) != RCL_RET_OK) {
    fatal_error("TODO give better description");
  }

  // create init_options
  rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator);

  // create node
  rcl_node_options_t node_ops = rcl_node_get_default_options();
  rclc_node_init_with_options(&node, "acquisition_system", "", &support, &node_ops);

  // time sync
  if (rmw_uros_sync_session(1000) != RMW_RET_OK) printf("Error on time sync (line %d)\n", __LINE__);

  // create joint_state_pub
  RCCHECK(rclc_publisher_init_best_effort(
      &joint_state_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState), "/joint_states"));

  // create clock_pub
  RCCHECK(rclc_publisher_init_best_effort(&clock_pub, &node,
                                          ROSIDL_GET_MSG_TYPE_SUPPORT(rosgraph_msgs, msg, Clock), "/clock"));

  // create odometry_pub
  RCCHECK(rclc_publisher_init_best_effort(
      &odometry_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "/odometry_ARM"));

  // create imu_pub
  RCCHECK(rclc_publisher_init_best_effort(&imu_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
                                          "/imu"));

  // create range_front_pub
  RCCHECK(rclc_publisher_init_best_effort(
      &range_front_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range), "/range_front"));

  // create range_left_pub
  RCCHECK(rclc_publisher_init_best_effort(
      &range_left_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range), "/range_left"));

  // create range_right_pub
  RCCHECK(rclc_publisher_init_best_effort(
      &range_right_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range), "/range_right"));

  // create range_back_pub
  RCCHECK(rclc_publisher_init_best_effort(
      &range_back_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range), "/range_back"));

  // create laser_scan_pub
  /*RCCHECK(rclc_publisher_init_best_effort(
        &laser_scan_pub,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan),
        "/laser_scan"));*/

  // create range_front_left_pub
  RCCHECK(rclc_publisher_init_best_effort(&range_front_left_pub, &node,
                                          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range),
                                          "/range_front_left"));

  // create range_front_right_pub
  RCCHECK(rclc_publisher_init_best_effort(&range_front_right_pub, &node,
                                          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range),
                                          "/range_front_right"));

  // create range_left_left_pub
  RCCHECK(rclc_publisher_init_best_effort(
      &range_left_left_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range), "/range_left_left"));

  // create range_left_right_pub
  RCCHECK(rclc_publisher_init_best_effort(&range_left_right_pub, &node,
                                          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range),
                                          "/range_left_right"));

  // create range_right_left_pub
  RCCHECK(rclc_publisher_init_best_effort(&range_right_left_pub, &node,
                                          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range),
                                          "/range_right_left"));

  // create range_right_right_pub
  RCCHECK(rclc_publisher_init_best_effort(&range_right_right_pub, &node,
                                          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range),
                                          "/range_right_right"));

  // create range_back_left_pub
  RCCHECK(rclc_publisher_init_best_effort(
      &range_back_left_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range), "/range_back_left"));

  // create range_back_right_pub
  RCCHECK(rclc_publisher_init_best_effort(&range_back_right_pub, &node,
                                          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range),
                                          "/range_back_right"));

  // create battery_state_pub
  RCCHECK(rclc_publisher_init_best_effort(&battery_state_pub, &node,
                                          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, BatteryState),
                                          "/battery_state"));

  // create temperature_air_pub
  RCCHECK(rclc_publisher_init_best_effort(&temperature_air_pub, &node,
                                          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Temperature),
                                          "/temperature_air"));

  // create temperature_battery_pub
  RCCHECK(rclc_publisher_init_best_effort(&temperature_battery_pub, &node,
                                          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Temperature),
                                          "/temperature_battery"));

  // create temperature_left_motor_pub
  RCCHECK(rclc_publisher_init_best_effort(&temperature_left_motor_pub, &node,
                                          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Temperature),
                                          "/temperature_left_motor"));

  // create temperature_left_motor_pub
  RCCHECK(rclc_publisher_init_best_effort(&temperature_right_motor_pub, &node,
                                          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Temperature),
                                          "/temperature_right_motor"));

  // create diagnostic_array_pub
  RCCHECK(rclc_publisher_init_best_effort(&diagnostic_array_pub, &node,
                                          ROSIDL_GET_MSG_TYPE_SUPPORT(diagnostic_msgs, msg, DiagnosticArray),
                                          "/diagnostic_array"));

  // configure output messages
  configure_msgs();

  // create cmd_vel_sub
  cmd_vel_sub = rcl_get_zero_initialized_subscription();
  RCCHECK(rclc_subscription_init_default(&cmd_vel_sub, &node,
                                         ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "/cmd_vel"));

  // Create a timer
  RCCHECK(
      rclc_timer_init_default2(&timer, &support, RCL_MS_TO_NS(PUBLISHER_PERIOD_MS), timer_callback, true));

  // Create executor
  RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
  RCCHECK(rclc_executor_add_subscription(&executor, &cmd_vel_sub, &cmd_vel_msg, &cmd_vel_callback,
                                         ON_NEW_DATA));  // ON_NEW_DATA does not work properly
  RCCHECK(rclc_executor_add_timer(&executor, &timer));

  // Run executor
  rclc_executor_spin(&executor);
}

rcl_ret_t send_diagnostic(struct timespec *ts) {
  static bool first = true;
  if (first) {
    // TODO temporary for testing
    diagnostic_array_msg.status.size = 1;
    ros2_strcpy(&diagnostic_array_msg.status.data[0].name, "Task deadline");
    ros2_strcpy(&diagnostic_array_msg.status.data[0].message, "The following tasks missed the deadline");
    INIT_BUFFER_LIKE(diagnostic_array_msg.status.data[0].values, kMaxNumberOfTasks);
    for (uint32_t i = 0; i < kMaxNumberOfTasks; i++) {
      INIT_STRING_LIKE(diagnostic_array_msg.status.data[0].values.data[i].key, 32, "");
      INIT_STRING_LIKE(diagnostic_array_msg.status.data[0].values.data[i].value, 32, "");
    }
    first = false;
  }
  rcl_ret_t ret;

  diagnostic_array_msg.header.stamp.sec = ts->tv_sec;
  diagnostic_array_msg.header.stamp.nanosec = ts->tv_nsec;

  if (!task_missed_deadline_sent) {
    diagnostic_array_msg.status.data[0].values.size = 1;
    ros2_strcpy(&diagnostic_array_msg.status.data[0].values.data[0].key, task_missed_deadline_name);
    sprintf(diagnostic_array_msg.status.data[0].values.data[0].value.data, "%lu",
            task_missed_deadline_amount);
    diagnostic_array_msg.status.data[0].values.data[0].value.size =
        strlen(diagnostic_array_msg.status.data[0].values.data[0].value.data);

    diagnostic_array_msg.status.size = 1;
    task_missed_deadline_sent = true;
    ret = rcl_publish(&diagnostic_array_pub, &diagnostic_array_msg, NULL);
    expect(ret == RCL_RET_OK, ret);
  } else {
    diagnostic_array_msg.status.size = 0;
  }

  return RCL_RET_OK;
}
