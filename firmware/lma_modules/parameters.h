#pragma once

// Battery
#define kBatteryCapacity              20  // Ah
#define kBatteryMaxVoltage            41.50
#define kBatteryMaxVoltageAd          2.938
#define kBatteryMinVoltage            36.2
#define kBatterySampleCurrent         30.00
#define kBatterySampleCurrentAd       1.914
#define kBatteryCurrentAnalogLsb      (3.3 / 65535)
#define kBatteryVoltageAnalogLsb      (3.3 / 65535)
#define kBatteryCurrentAnalogLsb      (3.3 / 65535)
#define kBatteryUpdatePeriod          2  // in seconds
#define kBatteryUpdatePeriodInSamples ((kBatteryUpdatePeriod * 1000) / SENSORS_TIMER_PERIOD)
#define kBatteryVoltageAngularCoef    (kBatteryVoltageAnalogLsb * kBatteryMaxVoltage / kBatteryMaxVoltageAd)
#define kBatteryVoltageLinearCoef     0.0
#define kBatteryCurrentAngularCoef \
  (kBatteryCurrentAnalogLsb * kBatterySampleCurrent / kBatterySampleCurrentAd)
#define kBatteryCurrentLinearCoef 0.0

// Sensor definitions

// IMU
extern const double kImuLinearAccelerationCovariance[9];
extern const double kImuAngularVelocityCovariance[9];
extern const double kImuOrientationCovariance[9];

// Ultrasonic sensors
#define kUltrasoundFieldOfView 0.139626  // 8 degrees
#define kUltrasoundMinRange    0.08      // 8 cm
#define kUltrasoundMaxRange    0.8       // 80 cm
#define kUltrasoundAnalogLsb   (3.3 / 65535.0)

#define kUltrasonicAngularCoef (1.21 / 19.86)
#define kUltrasonicLinearCoef  -25.0

// Laser sensors
#define kLaserFieldOfView 0.00872665  // 0.5 degrees
#define kLaserMinRange    0.0         // 0 m
#define kLaserMaxRange    40.0        // 40 m
