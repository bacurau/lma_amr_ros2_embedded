#include "diagnostic_msgs/msg/diagnostic_array.h"
#include "geometry_msgs/msg/twist.h"
#include "nav_msgs/msg/odometry.h"
#include "rosgraph_msgs/msg/clock.h"
#include "sensor_msgs/msg/battery_state.h"
#include "sensor_msgs/msg/imu.h"
#include "sensor_msgs/msg/joint_state.h"
#include "sensor_msgs/msg/range.h"
#include "sensor_msgs/msg/temperature.h"

/* Messages declaration */
struct microros_msgs {
  sensor_msgs__msg__JointState joint_state;
  sensor_msgs__msg__Imu imu;
  sensor_msgs__msg__Range range_front;
  sensor_msgs__msg__Range range_left;
  sensor_msgs__msg__Range range_right;
  sensor_msgs__msg__Range range_back;
  // sensor_msgs__msg__LaserScan  laser_scan;
  sensor_msgs__msg__Range range_front_left;
  sensor_msgs__msg__Range range_front_right;
  sensor_msgs__msg__Range range_left_left;
  sensor_msgs__msg__Range range_left_right;
  sensor_msgs__msg__Range range_right_left;
  sensor_msgs__msg__Range range_right_right;
  sensor_msgs__msg__Range range_back_left;
  sensor_msgs__msg__Range range_back_right;
  sensor_msgs__msg__BatteryState battery_state;
  sensor_msgs__msg__Temperature__Sequence temperature;
  diagnostic_msgs__msg__DiagnosticArray diagnostic_array;
  geometry_msgs__msg__Twist cmd_vel;
  rosgraph_msgs__msg__Clock clock;
  nav_msgs__msg__Odometry odometry;
};

void configure_msgs();