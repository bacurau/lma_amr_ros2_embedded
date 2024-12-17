#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

// FreeRTOs
#include "FreeRTOS.h"

// lma modules
#include "microros/inc/microros_msgs.h"
#include "microros/inc/msg_helper.h"
#include "parameters.h"

/* Message ID */
static uint32_t seq_no = 0;

/* Messages declaration */
struct microros_msgs msgs;

/* Function to allocate the messages */
void configure_msgs() {
  // Messages alocation area described in https://micro.ros.org/docs/tutorials/advanced/handling_type_memory/

  msgs.joint_state.header.frame_id.capacity = 20;
  msgs.joint_state.header.frame_id.data =
      (char *)pvPortMalloc(msgs.joint_state.header.frame_id.capacity * sizeof(char));
  sprintf(msgs.joint_state.header.frame_id.data, "%" PRIu32, seq_no);
  msgs.joint_state.header.frame_id.size = strlen(msgs.joint_state.header.frame_id.data);

  msgs.joint_state.name.capacity = 2;
  msgs.joint_state.name.data = (rosidl_runtime_c__String *)pvPortMalloc(msgs.joint_state.name.capacity *
                                                                        sizeof(rosidl_runtime_c__String));
  msgs.joint_state.name.size = 2;

  msgs.joint_state.name.data[0].capacity = 20;
  msgs.joint_state.name.data[0].data =
      (char *)pvPortMalloc(msgs.joint_state.name.data[0].capacity * sizeof(char));
  strcpy(msgs.joint_state.name.data[0].data, "Right_Motor_Whell_Joint");
  msgs.joint_state.name.data[0].size = strlen(msgs.joint_state.name.data[0].data);
  msgs.joint_state.name.data[1].capacity = 20;
  msgs.joint_state.name.data[1].data =
      (char *)pvPortMalloc(msgs.joint_state.name.data[1].capacity * sizeof(char));
  strcpy(msgs.joint_state.name.data[1].data, "Left_Motor_Whell_Joint");
  msgs.joint_state.name.data[1].size = strlen(msgs.joint_state.name.data[1].data);
  msgs.joint_state.name.size = 2;

  msgs.joint_state.position.capacity = 2;
  msgs.joint_state.position.data =
      (double *)pvPortMalloc(msgs.joint_state.position.capacity * sizeof(double));
  msgs.joint_state.position.data[0] = 0;
  msgs.joint_state.position.data[1] = 0;
  msgs.joint_state.position.size = 2;

  msgs.joint_state.velocity.capacity = 2;
  msgs.joint_state.velocity.data =
      (double *)pvPortMalloc(msgs.joint_state.velocity.capacity * sizeof(double));
  msgs.joint_state.velocity.data[0] = 0;
  msgs.joint_state.velocity.data[1] = 0;
  msgs.joint_state.velocity.size = 2;

  // NOT USED: not requiring allocation
  // msgs.joint_state.effort.capacity = 2;
  // msgs.joint_state.effort.data = (double*) pvPortMalloc(msgs.joint_state.effort.capacity * sizeof(double));
  // msgs.joint_state.effort.data[0]=-1;
  // msgs.joint_state.effort.data[1]=-1;
  // msgs.joint_state.effort.size = 2;

  msgs.imu.header.frame_id.capacity = 20;
  msgs.imu.header.frame_id.data = (char *)pvPortMalloc(msgs.imu.header.frame_id.capacity * sizeof(char));
  sprintf(msgs.imu.header.frame_id.data, "%" PRIu32, seq_no);
  msgs.imu.header.frame_id.size = strlen(msgs.imu.header.frame_id.data);

  msgs.imu.linear_acceleration_covariance[0] = kImuLinearAccelarationCovariance_0;
  msgs.imu.linear_acceleration_covariance[1] = kImuLinearAccelarationCovariance_1;
  msgs.imu.linear_acceleration_covariance[2] = kImuLinearAccelarationCovariance_2;
  msgs.imu.linear_acceleration_covariance[3] = kImuLinearAccelarationCovariance_3;
  msgs.imu.linear_acceleration_covariance[4] = kImuLinearAccelarationCovariance_4;
  msgs.imu.linear_acceleration_covariance[5] = kImuLinearAccelarationCovariance_5;
  msgs.imu.linear_acceleration_covariance[6] = kImuLinearAccelarationCovariance_6;
  msgs.imu.linear_acceleration_covariance[7] = kImuLinearAccelarationCovariance_7;
  msgs.imu.linear_acceleration_covariance[8] = kImuLinearAccelarationCovariance_8;

  msgs.imu.angular_velocity_covariance[0] = kImuAngularVelocityCovariance_0;
  msgs.imu.angular_velocity_covariance[1] = kImuAngularVelocityCovariance_1;
  msgs.imu.angular_velocity_covariance[2] = kImuAngularVelocityCovariance_2;
  msgs.imu.angular_velocity_covariance[3] = kImuAngularVelocityCovariance_3;
  msgs.imu.angular_velocity_covariance[4] = kImuAngularVelocityCovariance_4;
  msgs.imu.angular_velocity_covariance[5] = kImuAngularVelocityCovariance_5;
  msgs.imu.angular_velocity_covariance[6] = kImuAngularVelocityCovariance_6;
  msgs.imu.angular_velocity_covariance[7] = kImuAngularVelocityCovariance_7;
  msgs.imu.angular_velocity_covariance[8] = kImuAngularVelocityCovariance_8;

  msgs.imu.orientation_covariance[0] = kImuOrientationCovariance_0;
  msgs.imu.orientation_covariance[1] = kImuOrientationCovariance_1;
  msgs.imu.orientation_covariance[2] = kImuOrientationCovariance_2;
  msgs.imu.orientation_covariance[3] = kImuOrientationCovariance_3;
  msgs.imu.orientation_covariance[4] = kImuOrientationCovariance_4;
  msgs.imu.orientation_covariance[5] = kImuOrientationCovariance_5;
  msgs.imu.orientation_covariance[6] = kImuOrientationCovariance_6;
  msgs.imu.orientation_covariance[7] = kImuOrientationCovariance_7;
  msgs.imu.orientation_covariance[8] = kImuOrientationCovariance_8;

  msgs.range_front.header.frame_id.capacity = 40;
  msgs.range_front.header.frame_id.data =
      (char *)pvPortMalloc(msgs.range_front.header.frame_id.capacity * sizeof(char));
  sprintf(msgs.range_front.header.frame_id.data, "Front_Ultrasonic_Sensor_Link");
  msgs.range_front.header.frame_id.size = strlen(msgs.range_front.header.frame_id.data);

  msgs.range_front.field_of_view = ULTRASSOUND_FIELD_OF_VIEW;
  msgs.range_front.min_range = ULTRASSOUND_MIN_RANGE;
  msgs.range_front.max_range = ULTRASSOUND_MAX_RANGE;
  msgs.range_front.radiation_type = sensor_msgs__msg__Range__ULTRASOUND;

  msgs.range_left.header.frame_id.capacity = 40;
  msgs.range_left.header.frame_id.data =
      (char *)pvPortMalloc(msgs.range_left.header.frame_id.capacity * sizeof(char));
  sprintf(msgs.range_left.header.frame_id.data, "Left_Side_Ultrasonic_Sensor_Link");
  msgs.range_left.header.frame_id.size = strlen(msgs.range_left.header.frame_id.data);

  msgs.range_left.field_of_view = ULTRASSOUND_FIELD_OF_VIEW;
  msgs.range_left.min_range = ULTRASSOUND_MIN_RANGE;
  msgs.range_left.max_range = ULTRASSOUND_MAX_RANGE;
  msgs.range_left.radiation_type = sensor_msgs__msg__Range__ULTRASOUND;

  msgs.range_right.header.frame_id.capacity = 40;
  msgs.range_right.header.frame_id.data =
      (char *)pvPortMalloc(msgs.range_right.header.frame_id.capacity * sizeof(char));
  sprintf(msgs.range_right.header.frame_id.data, "Right_Side_Ultrasonic_Sensor_Link");
  msgs.range_right.header.frame_id.size = strlen(msgs.range_right.header.frame_id.data);

  msgs.range_right.field_of_view = ULTRASSOUND_FIELD_OF_VIEW;
  msgs.range_right.min_range = ULTRASSOUND_MIN_RANGE;
  msgs.range_right.max_range = ULTRASSOUND_MAX_RANGE;
  msgs.range_right.radiation_type = sensor_msgs__msg__Range__ULTRASOUND;

  msgs.range_back.header.frame_id.capacity = 40;
  msgs.range_back.header.frame_id.data =
      (char *)pvPortMalloc(msgs.range_back.header.frame_id.capacity * sizeof(char));
  sprintf(msgs.range_back.header.frame_id.data, "Botton_Ultrasonic_Sensor_Link");
  msgs.range_back.header.frame_id.size = strlen(msgs.range_back.header.frame_id.data);

  msgs.range_back.field_of_view = ULTRASSOUND_FIELD_OF_VIEW;
  msgs.range_back.min_range = ULTRASSOUND_MIN_RANGE;
  msgs.range_back.max_range = ULTRASSOUND_MAX_RANGE;
  msgs.range_back.radiation_type = sensor_msgs__msg__Range__ULTRASOUND;

  /*msgs.laser_scan.header.frame_id.capacity = 20;
  msgs.laser_scan.header.frame_id.data = (char*) pvPortMalloc(msgs.laser_scan.header.frame_id.capacity  *
  sizeof(char)); sprintf(msgs.laser_scan.header.frame_id.data, "%"PRIu32, seq_no);
  msgs.laser_scan.header.frame_id.size = strlen(msgs.laser_scan.header.frame_id.data);

          msgs.laser_scan.ranges.capacity = 8;
          msgs.laser_scan.ranges.data = (float*) pvPortMalloc(msgs.laser_scan.ranges.capacity *
  sizeof(float)); msgs.laser_scan.ranges.data[0]=0.0; msgs.laser_scan.ranges.data[1]=0.0;
          msgs.laser_scan.ranges.data[2]=0.0;
          msgs.laser_scan.ranges.data[3]=0.0;
          msgs.laser_scan.ranges.data[4]=0.0;
          msgs.laser_scan.ranges.data[5]=0.0;
          msgs.laser_scan.ranges.data[6]=0.0;
          msgs.laser_scan.ranges.data[7]=0.0;
          msgs.laser_scan.ranges.size = 8;

          msgs.laser_scan.intensities.capacity = 8;
          msgs.laser_scan.intensities.data = (float*) pvPortMalloc(msgs.laser_scan.intensities.capacity *
  sizeof(float)); msgs.laser_scan.intensities.data[0]=0.0; msgs.laser_scan.intensities.data[1]=0.0;
          msgs.laser_scan.intensities.data[2]=0.0;
          msgs.laser_scan.intensities.data[3]=0.0;
          msgs.laser_scan.intensities.data[4]=0.0;
          msgs.laser_scan.intensities.data[5]=0.0;
          msgs.laser_scan.intensities.data[6]=0.0;
          msgs.laser_scan.intensities.data[7]=0.0;
          msgs.laser_scan.intensities.size = 8;*/

  msgs.range_front_left.header.frame_id.capacity = 20;
  msgs.range_front_left.header.frame_id.data =
      (char *)pvPortMalloc(msgs.range_front_left.header.frame_id.capacity * sizeof(char));
  sprintf(msgs.range_front_left.header.frame_id.data, "%" PRIu32, seq_no);
  msgs.range_front_left.header.frame_id.size = strlen(msgs.range_front_left.header.frame_id.data);

  msgs.range_front_left.field_of_view = LASER_FIELD_OF_VIEW;
  msgs.range_front_left.min_range = LASER_MIN_RANGE;
  msgs.range_front_left.max_range = LASER_MAX_RANGE;
  msgs.range_front_left.radiation_type = sensor_msgs__msg__Range__INFRARED;

  msgs.range_front_right.header.frame_id.capacity = 20;
  msgs.range_front_right.header.frame_id.data =
      (char *)pvPortMalloc(msgs.range_front_right.header.frame_id.capacity * sizeof(char));
  sprintf(msgs.range_front_right.header.frame_id.data, "%" PRIu32, seq_no);
  msgs.range_front_right.header.frame_id.size = strlen(msgs.range_front_right.header.frame_id.data);

  msgs.range_front_right.field_of_view = LASER_FIELD_OF_VIEW;
  msgs.range_front_right.min_range = LASER_MIN_RANGE;
  msgs.range_front_right.max_range = LASER_MAX_RANGE;
  msgs.range_front_right.radiation_type = sensor_msgs__msg__Range__INFRARED;

  msgs.range_left_left.header.frame_id.capacity = 20;
  msgs.range_left_left.header.frame_id.data =
      (char *)pvPortMalloc(msgs.range_left_left.header.frame_id.capacity * sizeof(char));
  sprintf(msgs.range_left_left.header.frame_id.data, "%" PRIu32, seq_no);
  msgs.range_left_left.header.frame_id.size = strlen(msgs.range_left_left.header.frame_id.data);

  msgs.range_left_left.field_of_view = LASER_FIELD_OF_VIEW;
  msgs.range_left_left.min_range = LASER_MIN_RANGE;
  msgs.range_left_left.max_range = LASER_MAX_RANGE;
  msgs.range_left_left.radiation_type = sensor_msgs__msg__Range__INFRARED;

  msgs.range_left_right.header.frame_id.capacity = 20;
  msgs.range_left_right.header.frame_id.data =
      (char *)pvPortMalloc(msgs.range_left_right.header.frame_id.capacity * sizeof(char));
  sprintf(msgs.range_left_right.header.frame_id.data, "%" PRIu32, seq_no);
  msgs.range_left_right.header.frame_id.size = strlen(msgs.range_left_right.header.frame_id.data);

  msgs.range_left_right.field_of_view = LASER_FIELD_OF_VIEW;
  msgs.range_left_right.min_range = LASER_MIN_RANGE;
  msgs.range_left_right.max_range = LASER_MAX_RANGE;
  msgs.range_left_right.radiation_type = sensor_msgs__msg__Range__INFRARED;

  msgs.range_right_left.header.frame_id.capacity = 20;
  msgs.range_right_left.header.frame_id.data =
      (char *)pvPortMalloc(msgs.range_right_left.header.frame_id.capacity * sizeof(char));
  sprintf(msgs.range_right_left.header.frame_id.data, "%" PRIu32, seq_no);
  msgs.range_right_left.header.frame_id.size = strlen(msgs.range_right_left.header.frame_id.data);

  msgs.range_right_left.field_of_view = LASER_FIELD_OF_VIEW;
  msgs.range_right_left.min_range = LASER_MIN_RANGE;
  msgs.range_right_left.max_range = LASER_MAX_RANGE;
  msgs.range_right_left.radiation_type = sensor_msgs__msg__Range__INFRARED;

  msgs.range_right_right.header.frame_id.capacity = 20;
  msgs.range_right_right.header.frame_id.data =
      (char *)pvPortMalloc(msgs.range_right_right.header.frame_id.capacity * sizeof(char));
  sprintf(msgs.range_right_right.header.frame_id.data, "%" PRIu32, seq_no);
  msgs.range_right_right.header.frame_id.size = strlen(msgs.range_right_right.header.frame_id.data);

  msgs.range_right_right.field_of_view = LASER_FIELD_OF_VIEW;
  msgs.range_right_right.min_range = LASER_MIN_RANGE;
  msgs.range_right_right.max_range = LASER_MAX_RANGE;
  msgs.range_right_right.radiation_type = sensor_msgs__msg__Range__INFRARED;

  msgs.range_back_left.header.frame_id.capacity = 20;
  msgs.range_back_left.header.frame_id.data =
      (char *)pvPortMalloc(msgs.range_back_left.header.frame_id.capacity * sizeof(char));
  sprintf(msgs.range_back_left.header.frame_id.data, "%" PRIu32, seq_no);
  msgs.range_back_left.header.frame_id.size = strlen(msgs.range_back_left.header.frame_id.data);

  msgs.range_back_left.field_of_view = LASER_FIELD_OF_VIEW;
  msgs.range_back_left.min_range = LASER_MIN_RANGE;
  msgs.range_back_left.max_range = LASER_MAX_RANGE;
  msgs.range_back_left.radiation_type = sensor_msgs__msg__Range__INFRARED;

  msgs.range_back_right.header.frame_id.capacity = 20;
  msgs.range_back_right.header.frame_id.data =
      (char *)pvPortMalloc(msgs.range_back_right.header.frame_id.capacity * sizeof(char));
  sprintf(msgs.range_back_right.header.frame_id.data, "%" PRIu32, seq_no);
  msgs.range_back_right.header.frame_id.size = strlen(msgs.range_back_right.header.frame_id.data);

  msgs.range_back_right.field_of_view = LASER_FIELD_OF_VIEW;
  msgs.range_back_right.min_range = LASER_MIN_RANGE;
  msgs.range_back_right.max_range = LASER_MAX_RANGE;
  msgs.range_back_right.radiation_type = sensor_msgs__msg__Range__INFRARED;

  msgs.battery_state.header.frame_id.capacity = 20;
  msgs.battery_state.header.frame_id.data =
      (char *)pvPortMalloc(msgs.battery_state.header.frame_id.capacity * sizeof(char));
  sprintf(msgs.battery_state.header.frame_id.data, "%" PRIu32, seq_no);
  msgs.battery_state.header.frame_id.size = strlen(msgs.battery_state.header.frame_id.data);

  msgs.battery_state.capacity = BATTERY_CAPACITY;

  msgs.temperature.capacity = 4;
  msgs.temperature.data = (sensor_msgs__msg__Temperature *)pvPortMalloc(
      msgs.temperature.capacity * sizeof(sensor_msgs__msg__Temperature));
  msgs.temperature.size = 4;

  msgs.temperature.data[0].header.frame_id.capacity = 20;
  msgs.temperature.data[0].header.frame_id.data =
      (char *)pvPortMalloc(msgs.temperature.data[0].header.frame_id.capacity * sizeof(char));
  sprintf(msgs.temperature.data[0].header.frame_id.data, "%" PRIu32, seq_no);
  msgs.temperature.data[0].header.frame_id.size = strlen(msgs.temperature.data[0].header.frame_id.data);

  msgs.temperature.data[1].header.frame_id.capacity = 20;
  msgs.temperature.data[1].header.frame_id.data =
      (char *)pvPortMalloc(msgs.temperature.data[1].header.frame_id.capacity * sizeof(char));
  sprintf(msgs.temperature.data[1].header.frame_id.data, "%" PRIu32, seq_no);
  msgs.temperature.data[1].header.frame_id.size = strlen(msgs.temperature.data[1].header.frame_id.data);

  msgs.temperature.data[2].header.frame_id.capacity = 20;
  msgs.temperature.data[2].header.frame_id.data =
      (char *)pvPortMalloc(msgs.temperature.data[2].header.frame_id.capacity * sizeof(char));
  sprintf(msgs.temperature.data[2].header.frame_id.data, "%" PRIu32, seq_no);
  msgs.temperature.data[2].header.frame_id.size = strlen(msgs.temperature.data[2].header.frame_id.data);

  msgs.temperature.data[3].header.frame_id.capacity = 20;
  msgs.temperature.data[3].header.frame_id.data =
      (char *)pvPortMalloc(msgs.temperature.data[3].header.frame_id.capacity * sizeof(char));
  sprintf(msgs.temperature.data[3].header.frame_id.data, "%" PRIu32, seq_no);
  msgs.temperature.data[3].header.frame_id.size = strlen(msgs.temperature.data[3].header.frame_id.data);

  msgs.diagnostic_array.header.frame_id.capacity = 20;
  msgs.diagnostic_array.header.frame_id.data =
      (char *)pvPortMalloc(msgs.diagnostic_array.header.frame_id.capacity * sizeof(char));
  sprintf(msgs.diagnostic_array.header.frame_id.data, "%" PRIu32, seq_no);
  msgs.diagnostic_array.header.frame_id.size = strlen(msgs.diagnostic_array.header.frame_id.data);

  INIT_BUFFER_LIKE(msgs.diagnostic_array.status, 4);
  msgs.diagnostic_array.status.size = 4;
  // msgs.diagnostic_array.status.capacity = 4;
  // msgs.diagnostic_array.status.data = pvPortMalloc(sizeof(*msgs.diagnostic_array.status.data) *
  // msgs.diagnostic_array.status.capacity);

  // TODO These are not actualy being used for now
  INIT_STRING_LIKE(msgs.diagnostic_array.status.data[0].name, 23, "Sistema de Aquisição");
  INIT_STRING_LIKE(msgs.diagnostic_array.status.data[0].message, 45,
                   "Sistema de Aquisição iniciado corretamente");
  INIT_STRING_LIKE(msgs.diagnostic_array.status.data[0].hardware_id, 3, "00");
  INIT_BUFFER_LIKE(msgs.diagnostic_array.status.data[0].values, 16);

  INIT_STRING_LIKE(msgs.diagnostic_array.status.data[1].name, 8, "Motores");
  INIT_STRING_LIKE(msgs.diagnostic_array.status.data[1].message, 31, "Motores iniciados corretamente");
  INIT_STRING_LIKE(msgs.diagnostic_array.status.data[1].hardware_id, 3, "01");
  INIT_BUFFER_LIKE(msgs.diagnostic_array.status.data[1].values, 8);

  INIT_STRING_LIKE(msgs.diagnostic_array.status.data[2].name, 9, "Sensores");
  INIT_STRING_LIKE(msgs.diagnostic_array.status.data[2].message, 32, "Sensores iniciados corretamente");
  INIT_STRING_LIKE(msgs.diagnostic_array.status.data[2].hardware_id, 3, "02");
  INIT_BUFFER_LIKE(msgs.diagnostic_array.status.data[2].values, 8);

  INIT_STRING_LIKE(msgs.diagnostic_array.status.data[3].name, 8, "Bateria");
  INIT_STRING_LIKE(msgs.diagnostic_array.status.data[3].message, 30, "Bateria iniciada corretamente");
  INIT_STRING_LIKE(msgs.diagnostic_array.status.data[3].hardware_id, 3, "03");
  INIT_BUFFER_LIKE(msgs.diagnostic_array.status.data[3].values, 8);

  msgs.clock.clock.nanosec = 0.0;
  msgs.clock.clock.sec = 0.0;

  // This represents an estimate of a position and velocity in free space.
  // The pose in this message should be specified in the coordinate frame given by header.frame_id.
  // The twist in this message should be specified in the coordinate frame given by the child_frame_id
  msgs.odometry.header.frame_id.capacity = 20;
  msgs.odometry.header.frame_id.data =
      (char *)pvPortMalloc(msgs.odometry.header.frame_id.capacity * sizeof(char));
  sprintf(msgs.odometry.header.frame_id.data, "CORDINATE FRAME ID");
  msgs.odometry.header.frame_id.size = strlen(msgs.odometry.header.frame_id.data);

  msgs.odometry.child_frame_id.capacity = 20;
  msgs.odometry.child_frame_id.data =
      (char *)pvPortMalloc(msgs.odometry.child_frame_id.capacity * sizeof(char));
  sprintf(msgs.odometry.child_frame_id.data, "CORDINATE FRAME ID");
  msgs.odometry.child_frame_id.size = strlen(msgs.odometry.child_frame_id.data);
}