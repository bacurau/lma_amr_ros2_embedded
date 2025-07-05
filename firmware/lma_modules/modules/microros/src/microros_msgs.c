// C standard library
#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

// FreeRTOs
#include "FreeRTOS.h"

// lma modules
#include "microros/inc/microros_msg_helper.h"
#include "microros/inc/microros_msgs.h"
#include "nav_msgs/msg/odometry.h"
#include "parameters.h"

/* Messages declaration */
struct microros_msgs msgs;

#define CLEAR_MSG(x)              \
  do {                            \
    memset(&(x), 0, sizeof((x))); \
  } while (0)

/* Function to allocate the messages */
void configure_msgs() {
  // Messages alocation area described in https://micro.ros.org/docs/tutorials/advanced/handling_type_memory/

  // Joint state
  CLEAR_MSG(msgs.joint_state);
  ENSURE_OK(ros2_str_init_from(&msgs.joint_state.header.frame_id, "joint_state"));
  ENSURE_OK(ros2_init_sequence(&msgs.joint_state.name, sizeof(*msgs.joint_state.name.data), 2, 2));
  ENSURE_OK(ros2_str_init_from(&msgs.joint_state.name.data[0], "Right_Motor_Wheel_Joint"));
  ENSURE_OK(ros2_str_init_from(&msgs.joint_state.name.data[1], "Left_Motor_Wheel_Joint"));
  ENSURE_OK(ros2_init_sequence(&msgs.joint_state.position, sizeof(*msgs.joint_state.position.data), 2, 2));
  ENSURE_OK(ros2_init_sequence(&msgs.joint_state.velocity, sizeof(*msgs.joint_state.velocity.data), 2, 2));
  // msgs.joint_state.effort // NOT USED

  // IMU
  CLEAR_MSG(msgs.imu);
  ENSURE_OK(ros2_str_init_from(&msgs.imu.header.frame_id, "imu_link"));
  memcpy(msgs.imu.linear_acceleration_covariance, kImuLinearAccelerationCovariance,
         sizeof(kImuLinearAccelerationCovariance));
  memcpy(msgs.imu.angular_velocity_covariance, kImuAngularVelocityCovariance,
         sizeof(kImuAngularVelocityCovariance));
  memcpy(msgs.imu.orientation_covariance, kImuOrientationCovariance, sizeof(kImuOrientationCovariance));

  // Ultrasonics
  struct {
    sensor_msgs__msg__Range *msg;
    const char *frame_id;
  } ultrasonic_sensors[] = {
      {&msgs.range_front, "Front_Ultrasonic_Sensor_Link"},
      {&msgs.range_left, "Left_Side_Ultrasonic_Sensor_Link"},
      {&msgs.range_right, "Right_Side_Ultrasonic_Sensor_Link"},
      {&msgs.range_back, "Back_Side_Ultrasonic_Sensor_Link"},
  };

  for (size_t i = 0; i < sizeof(ultrasonic_sensors) / sizeof(ultrasonic_sensors[0]); i++) {
    CLEAR_MSG(*ultrasonic_sensors[i].msg);
    ENSURE_OK(
        ros2_str_init_from(&ultrasonic_sensors[i].msg->header.frame_id, ultrasonic_sensors[i].frame_id));
    ultrasonic_sensors[i].msg->field_of_view = kUltrasoundFieldOfView;
    ultrasonic_sensors[i].msg->min_range = kUltrasoundMinRange;
    ultrasonic_sensors[i].msg->max_range = kUltrasoundMaxRange;
    ultrasonic_sensors[i].msg->radiation_type = sensor_msgs__msg__Range__ULTRASOUND;
  }

  // Infrared laser range sensors
  struct {
    sensor_msgs__msg__Range *msg;
    const char *frame_id;
  } ir_ranges[] = {
      {&msgs.range_front_left, "range_front_left_Link"}, {&msgs.range_front_right, "range_front_right_Link"},
      {&msgs.range_left_left, "range_left_left_Link"},   {&msgs.range_left_right, "range_left_right_Link"},
      {&msgs.range_right_left, "range_right_left_Link"}, {&msgs.range_right_right, "range_right_right_Link"},
      {&msgs.range_back_left, "range_back_left_Link"},   {&msgs.range_back_right, "range_back_right_Link"},
  };

  for (int i = 0; i < sizeof(ir_ranges) / sizeof(ir_ranges[0]); i++) {
    CLEAR_MSG(*ir_ranges[i].msg);
    ENSURE_OK(ros2_str_init_from(&ir_ranges[i].msg->header.frame_id, ir_ranges[i].frame_id));
    ir_ranges[i].msg->field_of_view = kLaserFieldOfView;
    ir_ranges[i].msg->min_range = kLaserMinRange;
    ir_ranges[i].msg->max_range = kLaserMaxRange;
    ir_ranges[i].msg->radiation_type = sensor_msgs__msg__Range__INFRARED;
  }

  // Battery
  CLEAR_MSG(msgs.battery_state);
  ENSURE_OK(ros2_str_init_from(&msgs.battery_state.header.frame_id, "main_battery"));
  msgs.battery_state.capacity = kBatteryCapacity;

  // Temperature sensors
  CLEAR_MSG(msgs.temperature);
  ENSURE_OK(ros2_init_sequence(&msgs.temperature, sizeof(*msgs.temperature.data), 4, 4));
  ENSURE_OK(ros2_str_init_from(&msgs.temperature.data[0].header.frame_id, "temp_0"));
  ENSURE_OK(ros2_str_init_from(&msgs.temperature.data[1].header.frame_id, "temp_1"));
  ENSURE_OK(ros2_str_init_from(&msgs.temperature.data[2].header.frame_id, "temp_2"));
  ENSURE_OK(ros2_str_init_from(&msgs.temperature.data[3].header.frame_id, "temp_3"));

  // diagnostic_array
  CLEAR_MSG(msgs.diagnostic_array);
  ENSURE_OK(ros2_str_init_from(&msgs.diagnostic_array.header.frame_id, "robot_diagnostic_array"));
  ENSURE_OK(
      ros2_init_sequence(&msgs.diagnostic_array.status, sizeof(*msgs.diagnostic_array.status.data), 4, 4));

  // TODO These are not actually being used for now
  ENSURE_OK(ros2_str_init_from(&msgs.diagnostic_array.status.data[0].name, "Sistema de Aquisição"));
  ENSURE_OK(ros2_str_init_from(&msgs.diagnostic_array.status.data[0].message,
                               "Sistema de Aquisição iniciado corretamente"));
  ENSURE_OK(ros2_str_init_from(&msgs.diagnostic_array.status.data[0].hardware_id, "00"));
  ENSURE_OK(ros2_init_sequence(&msgs.diagnostic_array.status.data[0].values,
                               sizeof(*msgs.diagnostic_array.status.data[0].values.data), 16, 16));

  ENSURE_OK(ros2_str_init_from(&msgs.diagnostic_array.status.data[1].name, "Motores"));
  ENSURE_OK(
      ros2_str_init_from(&msgs.diagnostic_array.status.data[1].message, "Motores iniciados corretamente"));
  ENSURE_OK(ros2_str_init_from(&msgs.diagnostic_array.status.data[1].hardware_id, "01"));
  ENSURE_OK(ros2_init_sequence(&msgs.diagnostic_array.status.data[1].values,
                               sizeof(*msgs.diagnostic_array.status.data[1].values.data), 8, 8));

  ENSURE_OK(ros2_str_init_from(&msgs.diagnostic_array.status.data[2].name, "Sensores"));
  ENSURE_OK(
      ros2_str_init_from(&msgs.diagnostic_array.status.data[2].message, "Sensores iniciados corretamente"));
  ENSURE_OK(ros2_str_init_from(&msgs.diagnostic_array.status.data[2].hardware_id, "02"));
  ENSURE_OK(ros2_init_sequence(&msgs.diagnostic_array.status.data[2].values,
                               sizeof(*msgs.diagnostic_array.status.data[2].values.data), 8, 8));

  ENSURE_OK(ros2_str_init_from(&msgs.diagnostic_array.status.data[3].name, "Bateria"));
  ENSURE_OK(
      ros2_str_init_from(&msgs.diagnostic_array.status.data[3].message, "Bateria iniciada corretamente"));
  ENSURE_OK(ros2_str_init_from(&msgs.diagnostic_array.status.data[3].hardware_id, "03"));
  ENSURE_OK(ros2_init_sequence(&msgs.diagnostic_array.status.data[3].values,
                               sizeof(*msgs.diagnostic_array.status.data[3].values.data), 8, 8));

  // This represents an estimate of a position and velocity in free space.
  // The pose in this message should be specified in the coordinate frame given by header.frame_id.
  // The twist in this message should be specified in the coordinate frame given by the child_frame_id
  CLEAR_MSG(msgs.odometry);
  ENSURE_OK(ros2_str_init_from(&msgs.odometry.header.frame_id, "coordinate link"));
  ENSURE_OK(ros2_str_init_from(&msgs.odometry.child_frame_id, "twist link"));

  // Clock
  CLEAR_MSG(msgs.clock);
}
