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
#define kImuLinearAccelarationCovariance_0 (0)
#define kImuLinearAccelarationCovariance_1 (0)
#define kImuLinearAccelarationCovariance_2 (0)
#define kImuLinearAccelarationCovariance_3 (0)
#define kImuLinearAccelarationCovariance_4 (0)
#define kImuLinearAccelarationCovariance_5 (0)
#define kImuLinearAccelarationCovariance_6 (0)
#define kImuLinearAccelarationCovariance_7 (0)
#define kImuLinearAccelarationCovariance_8 (0)

#define kImuAngularVelocityCovariance_0 (0)
#define kImuAngularVelocityCovariance_1 (0)
#define kImuAngularVelocityCovariance_2 (0)
#define kImuAngularVelocityCovariance_3 (0)
#define kImuAngularVelocityCovariance_4 (0)
#define kImuAngularVelocityCovariance_5 (0)
#define kImuAngularVelocityCovariance_6 (0)
#define kImuAngularVelocityCovariance_7 (0)
#define kImuAngularVelocityCovariance_8 (0)

#define kImuOrientationCovariance_0 (0)
#define kImuOrientationCovariance_1 (0)
#define kImuOrientationCovariance_2 (0)
#define kImuOrientationCovariance_3 (0)
#define kImuOrientationCovariance_4 (0)
#define kImuOrientationCovariance_5 (0)
#define kImuOrientationCovariance_6 (0)
#define kImuOrientationCovariance_7 (0)
#define kImuOrientationCovariance_8 (0)

// Ultrassonic sensors
#define kUltrassoundFieldOfView 0.139626  // 8 degrees
#define kUltrassoundMinRange    0.08      // 8 cm
#define kUltrassoundMaxRange    0.8       // 80 cm
#define kUltrassoundAnalogLsb   (3.3 / 65535.0)

#define kUltrassonicAngularCoef (1.21 / 19.86)
#define kUltrassonicLinearCoef  -25.0

// Laser sensors
#define kLaserFieldOfView 0.00872665  // 0.5 degrees
#define kLaserMinRange    0.0         // 0 m
#define kLaserMaxRange    40.0        // 40 m
