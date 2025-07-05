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

// TODO update path so include is in the form microros/msg_helper.h

// LMA sources
#include "error_handling.h"
#include "microros/inc/microros.h"
#include "microros/inc/microros_msg_helper.h"
#include "microros/inc/microros_msgs.h"
#include "monitor.h"
#include "mpmc.h"
#include "rcl/types.h"
#include "shared_data.h"
#include "task.h"
#include "tasks_parameters.h"
#include "utils.h"

// C standard library
#include <inttypes.h>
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
#include <sensor_msgs/msg/range.h>        // for the ultrasonic and laser distance sensors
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

/* Definitions for ultrasonicMutex */
extern osMutexId_t ultrasonicMutexHandle;

/* Definitions for laserMutex */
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

/* Global structs for data exchange */
extern commandStruct ROS_cmd;
extern statusMessageStruct status_message[4];

// Messages struct
extern struct microros_msgs msgs;

// extern encoderStruct encoder_struct;
// extern odometryStruct odometry_struct;
// extern imuStruct imu_struct;
// extern ultrasonicSensorsStruct ultrasonic_sensors_struct;
// extern laserSensorsStruct laser_sensors_struct;
// extern tempSensorsStruct temp_sensors_struct;
// extern batteryStruct battery_struct;
extern voltageCurrentStruct voltage_current_struct[12];
// extern motorsCurrentStruct motors_current;

/* Definitions for SystemControllerTask */
extern osThreadId_t SystemControllerTaskHandle;

// Jetson status
extern unsigned char ucJetsonConnectedFlag;

extern float TEST_LEFT_MOTOR_CURRENT, TEST_RIGHT_MOTOR_CURRENT;

static bool first_time = true;
static monitor_id_t monitor_id;

static enum mpmc_error_t mpmc_error;
static mpmc_bitfield encoder_mpmc_bitfield;
static mpmc_bitfield laser_mpmc_bitfield;
static mpmc_bitfield temp_sensors_mpmc_bitfield;
static mpmc_bitfield ultrasonic_sensors_mpmc_bitfield;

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
    assert(mpmc_register_for_notification(&ultrasonic_sensors_mpmc, &ultrasonic_sensors_mpmc_bitfield) ==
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

    msgs.clock.clock.sec = ts.tv_sec;
    msgs.clock.clock.nanosec = ts.tv_nsec;

    // Publish clock
    rcl_ret_t ret_clock = rcl_publish(&clock_pub, &msgs.clock, NULL);
    if (ret_clock != RCL_RET_OK) {
      printf("Error publishing clock (line %d)\n", __LINE__);
      temp_break();
    }

    // Check if encoders are being updated

    encoderStruct *encoders = NULL;
    mpmc_error = mpmc_read_start(&encoder_mpmc, encoder_mpmc_bitfield, 0, (void **)&encoders);
    if (mpmc_error == MPMC_OK) {
      // Create the Header
      msgs.joint_state.header.stamp.sec = ts.tv_sec;
      msgs.joint_state.header.stamp.nanosec = ts.tv_nsec;

      // sprintf(msgs.joint_state.header.frame_id.data, "%ld", seq_no);
      // msgs.joint_state.header.frame_id.size = strlen(msgs.joint_state.header.frame_id.data);

      msgs.joint_state.position.data[1] = encoders->positionLeft;
      msgs.joint_state.position.data[0] = encoders->positionRight;
      msgs.joint_state.velocity.data[1] = encoders->velocityLeft;
      msgs.joint_state.velocity.data[0] = encoders->velocityRight;
      // msgs.joint_state.effort.data[0] = -1;
      // msgs.joint_state.effort.data[1] = -1;

      // Publish the message
      rcl_ret_t ret = rcl_publish(&joint_state_pub, &msgs.joint_state, NULL);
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
      msgs.odometry.header.stamp.sec = ts.tv_sec;
      msgs.odometry.header.stamp.nanosec = ts.tv_nsec;

      // sprintf(msgs.odometry.header.frame_id.data, "%ld", seq_no);
      // msgs.odometry.header.frame_id.size = strlen(msgs.odometry.header.frame_id.data);

      msgs.odometry.pose.pose.position.x = odometry_struct.position[0];
      msgs.odometry.pose.pose.position.y = odometry_struct.position[1];
      msgs.odometry.pose.pose.position.z = odometry_struct.position[2];
      msgs.odometry.pose.pose.orientation.x = odometry_struct.orientation[0];
      msgs.odometry.pose.pose.orientation.y = odometry_struct.orientation[1];
      msgs.odometry.pose.pose.orientation.z = odometry_struct.orientation[2];
      msgs.odometry.pose.pose.orientation.w = odometry_struct.orientation[3];
      msgs.odometry.twist.twist.linear.x = odometry_struct.velocityPosition[0];
      msgs.odometry.twist.twist.linear.y = odometry_struct.velocityPosition[1];
      msgs.odometry.twist.twist.linear.z = odometry_struct.velocityPosition[2];
      msgs.odometry.twist.twist.angular.x = odometry_struct.velocityOrientation[0];
      msgs.odometry.twist.twist.angular.y = odometry_struct.velocityOrientation[1];
      msgs.odometry.twist.twist.angular.z = odometry_struct.velocityOrientation[2];

      // Release mutex
      osSemaphoreRelease(odometryMutexHandle);

      // Publish the message
      rcl_ret_t ret = rcl_publish(&odometry_pub, &msgs.odometry, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing odometry (line %d)\n", __LINE__);
        temp_break();
      }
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
      msgs.imu.header.stamp.sec = ts.tv_sec;
      msgs.imu.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(msgs.imu.header.frame_id.data, "%ld", seq_no);
      // msgs.imu.header.frame_id.size = strlen(msgs.imu.header.frame_id.data);

      msgs.imu.linear_acceleration.x = imu_struct.linearAcceleration[0];
      msgs.imu.linear_acceleration.y = imu_struct.linearAcceleration[1];
      msgs.imu.linear_acceleration.z = imu_struct.linearAcceleration[2];

      msgs.imu.angular_velocity.x = imu_struct.angularVelocity[0];
      msgs.imu.angular_velocity.y = imu_struct.angularVelocity[1];
      msgs.imu.angular_velocity.z = imu_struct.angularVelocity[2];

      msgs.imu.orientation.w = imu_struct.orientation[0];
      msgs.imu.orientation.x = imu_struct.orientation[1];
      msgs.imu.orientation.y = imu_struct.orientation[2];
      msgs.imu.orientation.z = imu_struct.orientation[3];

      // Release mutex
      osMutexRelease(imuMutexHandle);

      // Publish the message
      rcl_ret_t ret = rcl_publish(&imu_pub, &msgs.imu, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing joint_state (line %d)\n", __LINE__);
        temp_break();
      }
    } else {
      // Release mutex
      osMutexRelease(imuMutexHandle);
    }

    // Check if ultrasonics are being updated
    ultrasonicSensorsStruct *ultrasonic_sensors;
    if (mpmc_read_start(&ultrasonic_sensors_mpmc, ultrasonic_sensors_mpmc_bitfield, 0,
                        (void **)&ultrasonic_sensors) == MPMC_OK) {
      // Create the Header
      msgs.range_front.header.stamp.sec = ts.tv_sec;
      msgs.range_front.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(msgs.range_front.header.frame_id.data, "%ld", seq_no);
      // msgs.range_front.header.frame_id.size = strlen(msgs.range_front.header.frame_id.data);
      msgs.range_front.range = ultrasonic_sensors->ultrasonicSensors[0];

      // Create the Header
      msgs.range_left.header.stamp.sec = ts.tv_sec;
      msgs.range_left.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(msgs.range_left.header.frame_id.data, "%ld", seq_no);
      // msgs.range_left.header.frame_id.size = strlen(msgs.range_left.header.frame_id.data);
      msgs.range_left.range = ultrasonic_sensors->ultrasonicSensors[1];

      // Create the Header
      msgs.range_right.header.stamp.sec = ts.tv_sec;
      msgs.range_right.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(msgs.range_right.header.frame_id.data, "%ld", seq_no);
      // msgs.range_right.header.frame_id.size = strlen(msgs.range_right.header.frame_id.data);
      msgs.range_right.range = ultrasonic_sensors->ultrasonicSensors[2];

      // Create the Header
      msgs.range_back.header.stamp.sec = ts.tv_sec;
      msgs.range_back.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(msgs.range_back.header.frame_id.data, "%ld", seq_no);
      // msgs.range_back.header.frame_id.size = strlen(msgs.range_back.header.frame_id.data);
      msgs.range_back.range = ultrasonic_sensors->ultrasonicSensors[3];

      // Publish the message
      rcl_ret_t ret = rcl_publish(&range_front_pub, &msgs.range_front, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing joint_state (line %d)\n", __LINE__);
        temp_break();
      }
      ret = rcl_publish(&range_left_pub, &msgs.range_left, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing joint_state (line %d)\n", __LINE__);
        temp_break();
      }
      ret = rcl_publish(&range_right_pub, &msgs.range_right, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing joint_state (line %d)\n", __LINE__);
        temp_break();
      }
      ret = rcl_publish(&range_back_pub, &msgs.range_back, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing joint_state (line %d)\n", __LINE__);
        temp_break();
      }
      mpmc_read_end(&ultrasonic_sensors_mpmc);
    }

    // Check if lasers are being updated
    laserSensorsStruct *laser_sensors;
    if (mpmc_read_start(&laser_mpmc, laser_mpmc_bitfield, 0, (void **)&laser_sensors) == MPMC_OK) {
      // Register that the message was sent
      laser_sensors->sent = 1;

      // Create the Header
      // msgs.laser_scan.header.stamp.sec = ts.tv_sec;
      // msgs.laser_scan.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(msgs.laser_scan.header.frame_id.data, "%ld", seq_no);
      // msgs.laser_scan.header.frame_id.size = strlen(msgs.laser_scan.header.frame_id.data);

      // Create the Header
      msgs.range_front_left.header.stamp.sec = ts.tv_sec;
      msgs.range_front_left.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(msgs.range_front_left.header.frame_id.data, "%ld", seq_no);
      // msgs.range_front_left.header.frame_id.size = strlen(msgs.range_front_left.header.frame_id.data);
      msgs.range_front_left.range = laser_sensors->laserSensors[0];

      // Create the Header
      msgs.range_front_right.header.stamp.sec = ts.tv_sec;
      msgs.range_front_right.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(msgs.range_front_right.header.frame_id.data, "%ld", seq_no);
      // msgs.range_front_right.header.frame_id.size = strlen(msgs.range_front_right.header.frame_id.data);
      msgs.range_front_right.range = laser_sensors->laserSensors[1];

      // Create the Header
      msgs.range_left_left.header.stamp.sec = ts.tv_sec;
      msgs.range_left_left.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(msgs.range_left_left.header.frame_id.data, "%ld", seq_no);
      // msgs.range_left_left.header.frame_id.size = strlen(msgs.range_left_left.header.frame_id.data);
      msgs.range_left_left.range = laser_sensors->laserSensors[2];

      // Create the Header
      msgs.range_left_right.header.stamp.sec = ts.tv_sec;
      msgs.range_left_right.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(msgs.range_left_right.header.frame_id.data, "%ld", seq_no);
      // msgs.range_left_right.header.frame_id.size = strlen(msgs.range_left_right.header.frame_id.data);
      msgs.range_left_right.range = laser_sensors->laserSensors[3];

      // Create the Header
      msgs.range_right_left.header.stamp.sec = ts.tv_sec;
      msgs.range_right_left.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(msgs.range_right_left.header.frame_id.data, "%ld", seq_no);
      // msgs.range_right_left.header.frame_id.size = strlen(msgs.range_front_right.header.frame_id.data);
      msgs.range_right_left.range = laser_sensors->laserSensors[4];

      // Create the Header
      msgs.range_right_right.header.stamp.sec = ts.tv_sec;
      msgs.range_right_right.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(msgs.range_right_right.header.frame_id.data, "%ld", seq_no);
      // msgs.range_right_right.header.frame_id.size = strlen(msgs.range_right_right.header.frame_id.data);
      msgs.range_right_right.range = laser_sensors->laserSensors[5];

      // Create the Header
      msgs.range_back_left.header.stamp.sec = ts.tv_sec;
      msgs.range_back_left.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(msgs.range_back_left.header.frame_id.data, "%ld", seq_no);
      // msgs.range_back_left.header.frame_id.size = strlen(msgs.range_back_left.header.frame_id.data);
      msgs.range_back_left.range = laser_sensors->laserSensors[6];

      // Create the Header
      msgs.range_back_right.header.stamp.sec = ts.tv_sec;
      msgs.range_back_right.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(msgs.range_back_right.header.frame_id.data, "%ld", seq_no);
      // msgs.range_back_right.header.frame_id.size = strlen(msgs.range_back_right.header.frame_id.data);
      msgs.range_back_right.range = laser_sensors->laserSensors[7];

      // Publish the message
      rcl_ret_t ret = rcl_publish(&range_front_left_pub, &msgs.range_front_left, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing joint_state (line %d)\n", __LINE__);
        temp_break();
      }
      ret = rcl_publish(&range_front_right_pub, &msgs.range_front_right, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing joint_state (line %d)\n", __LINE__);
        temp_break();
      }
      ret = rcl_publish(&range_left_left_pub, &msgs.range_left_left, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing joint_state (line %d)\n", __LINE__);
        temp_break();
      }
      ret = rcl_publish(&range_left_right_pub, &msgs.range_left_right, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing joint_state (line %d)\n", __LINE__);
        temp_break();
      }
      ret = rcl_publish(&range_right_left_pub, &msgs.range_right_left, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing joint_state (line %d)\n", __LINE__);
        temp_break();
      }
      ret = rcl_publish(&range_right_right_pub, &msgs.range_right_right, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing joint_state (line %d)\n", __LINE__);
        temp_break();
      }
      ret = rcl_publish(&range_back_left_pub, &msgs.range_back_left, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing joint_state (line %d)\n", __LINE__);
        temp_break();
      }
      ret = rcl_publish(&range_back_right_pub, &msgs.range_back_right, NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing joint_state (line %d)\n", __LINE__);
        temp_break();
      }
      mpmc_read_end(&laser_mpmc);
    }

    // Check if battery is being updated
    osMutexAcquire(batteryStatusMutexHandle, osWaitForever);
    if (!battery_struct.sent) {
      // Register that the message was sent
      battery_struct.sent = 1;

      // Create the Header
      msgs.battery_state.header.stamp.sec = ts.tv_sec;
      msgs.battery_state.header.stamp.nanosec = ts.tv_nsec;
      // sprintf(msgs.battery_state.header.frame_id.data, "%ld", seq_no);
      // msgs.battery_state.header.frame_id.size = strlen(msgs.battery_state.header.frame_id.data);

      msgs.battery_state.current = battery_struct.dCurrent;
      msgs.battery_state.voltage = battery_struct.dVoltage;
      msgs.battery_state.charge = battery_struct.dCharge;
      msgs.battery_state.percentage = battery_struct.dPercentage;

      // Release mutex
      osMutexRelease(batteryStatusMutexHandle);

      // Publish the message
      rcl_ret_t ret = rcl_publish(&battery_state_pub, &msgs.battery_state, NULL);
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
      msgs.temperature.data[0].header.stamp.sec = ts.tv_sec;
      msgs.temperature.data[0].header.stamp.nanosec = ts.tv_nsec;
      // sprintf(msgs.temperature.data[0].header.frame_id.data, "%ld", seq_no);
      // msgs.temperature.data[0].header.frame_id.size = strlen(msgs.temperature.header.frame_id.data);

      msgs.temperature.data[0].temperature = temp_sensors->tempAir;

      // Create the Header
      msgs.temperature.data[1].header.stamp.sec = ts.tv_sec;
      msgs.temperature.data[1].header.stamp.nanosec = ts.tv_nsec;
      // sprintf(msgs.temperature.data[1].header.frame_id.data, "%ld", seq_no);
      // msgs.temperature.data[1].header.frame_id.size = strlen(msgs.temperature.header.frame_id.data);

      msgs.temperature.data[1].temperature = temp_sensors->tempBattery;

      // Create the Header
      msgs.temperature.data[2].header.stamp.sec = ts.tv_sec;
      msgs.temperature.data[2].header.stamp.nanosec = ts.tv_nsec;
      // sprintf(msgs.temperature.data[2].header.frame_id.data, "%ld", seq_no);
      // msgs.temperature.data[2].header.frame_id.size = strlen(msgs.temperature.header.frame_id.data);

      // msgs.temperature.data[2].temperature = temp_sensors->tempLeftMotor;
      msgs.temperature.data[2].temperature = TEST_LEFT_MOTOR_CURRENT;

      // Create the Header
      msgs.temperature.data[3].header.stamp.sec = ts.tv_sec;
      msgs.temperature.data[3].header.stamp.nanosec = ts.tv_nsec;
      // sprintf(msgs.temperature.data[3].header.frame_id.data, "%ld", seq_no);
      // msgs.temperature.data[3].header.frame_id.size = strlen(msgs.temperature.header.frame_id.data);

      // msgs.temperature.data[3].temperature = temp_sensors->tempRightMotor;
      msgs.temperature.data[3].temperature = TEST_RIGHT_MOTOR_CURRENT;

      // Publish the message
      rcl_ret_t ret = rcl_publish(&temperature_air_pub, &msgs.temperature.data[0], NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing air temperature (line %d)\n", __LINE__);
        temp_break();
      }
      ret = rcl_publish(&temperature_battery_pub, &msgs.temperature.data[1], NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing battery temperature (line %d)\n", __LINE__);
        temp_break();
      }
      ret = rcl_publish(&temperature_left_motor_pub, &msgs.temperature.data[2], NULL);
      if (ret != RCL_RET_OK) {
        printf("Error publishing left motor temperature (line %d)\n", __LINE__);
        temp_break();
      }
      ret = rcl_publish(&temperature_right_motor_pub, &msgs.temperature.data[3], NULL);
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

  ucJetsonConnectedFlag = CONNECTED;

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
  // while (rmw_uros_ping_agent(500, 1) != RMW_RET_OK) {
  //   // Toggle the LED3 (red)
  //   // HAL_GPIO_TogglePin(LD3_GPIO_Port , LD3_Pin);
  //   osDelay(500);
  // }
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
  RCCHECK(rclc_executor_add_subscription(&executor, &cmd_vel_sub, &msgs.cmd_vel, &cmd_vel_callback,
                                         ON_NEW_DATA));  // ON_NEW_DATA does not work properly
  RCCHECK(rclc_executor_add_timer(&executor, &timer));

  // Run executor
  rclc_executor_spin(&executor);
}

rcl_ret_t send_diagnostic(struct timespec *ts) {
  static bool first = true;
  if (first) {
    // TODO temporary for testing
    msgs.diagnostic_array.status.size = 1;
    ENSURE_OK(ros2_strcpy(&msgs.diagnostic_array.status.data[0].name, "Task deadline", false));
    ENSURE_OK(ros2_strcpy(&msgs.diagnostic_array.status.data[0].message,
                          "The following tasks missed the deadline", false));
    ENSURE_OK(ros2_init_sequence(&msgs.diagnostic_array.status.data[0].values,
                                 sizeof(*msgs.diagnostic_array.status.data[0].values.data), kMaxNumberOfTasks,
                                 kMaxNumberOfTasks));

    for (uint32_t i = 0; i < kMaxNumberOfTasks; i++) {
      ENSURE_OK(ros2_str_init_with_capacity(&msgs.diagnostic_array.status.data[0].values.data[i].key, 32));
      ENSURE_OK(ros2_str_init_with_capacity(&msgs.diagnostic_array.status.data[0].values.data[i].value, 32));
    }
    first = false;
  }
  rcl_ret_t ret;

  msgs.diagnostic_array.header.stamp.sec = ts->tv_sec;
  msgs.diagnostic_array.header.stamp.nanosec = ts->tv_nsec;

  if (!task_missed_deadline_sent) {
    msgs.diagnostic_array.status.data[0].values.size = 1;
    ros2_strcpy(&msgs.diagnostic_array.status.data[0].values.data[0].key, task_missed_deadline_name, false);
    sprintf(msgs.diagnostic_array.status.data[0].values.data[0].value.data, "%" PRIu32,
            task_missed_deadline_amount);
    msgs.diagnostic_array.status.data[0].values.data[0].value.size =
        strlen(msgs.diagnostic_array.status.data[0].values.data[0].value.data);

    msgs.diagnostic_array.status.size = 1;
    task_missed_deadline_sent = true;
    ret = rcl_publish(&diagnostic_array_pub, &msgs.diagnostic_array, NULL);
    expect(ret == RCL_RET_OK, ret);
  } else {
    msgs.diagnostic_array.status.size = 0;
  }

  return RCL_RET_OK;
}
