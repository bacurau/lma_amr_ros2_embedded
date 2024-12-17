// Battery
#define BATTERY_CAPACITY                 20  // Ah
#define BATTERY_MAX_VOLTAGE              41.50
#define BATTERY_MAX_VOLTAGE_AD           2.938
#define BATTERY_MIN_VOLTAGE              36.2
#define BATTERY_SAMPLE_CURRENT           30.00
#define BATTERY_SAMPLE_CURRENT_AD        1.914
#define BATTERY_CURRENT_ANALOG_LSB       (3.3 / 65535)
#define BATTERY_VOLTAGE_ANALOG_LSB       (3.3 / 65535)
#define BATTERY_CURRENT_ANALOG_LSB       (3.3 / 65535)
#define BATTERY_UPDATE_PERIOD            2  // in seconds
#define BATTERY_UPDATE_PERIOD_IN_SAMPLES ((BATTERY_UPDATE_PERIOD * 1000) / SENSORS_TIMER_PERIOD)
#define BATTERY_VOLTAGE_ANGULAR_COEF \
  (BATTERY_VOLTAGE_ANALOG_LSB * BATTERY_MAX_VOLTAGE / BATTERY_MAX_VOLTAGE_AD)
#define BATTERY_VOLTAGE_LINEAR_COEF 0.0
#define BATTERY_CURRENT_ANGULAR_COEF \
  (BATTERY_CURRENT_ANALOG_LSB * BATTERY_SAMPLE_CURRENT / BATTERY_SAMPLE_CURRENT_AD)
#define BATTERY_CURRENT_LINEAR_COEF 0.0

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
#define ULTRASSOUND_FIELD_OF_VIEW 0.139626  // 8 degrees
#define ULTRASSOUND_MIN_RANGE     0.08      // 8 cm
#define ULTRASSOUND_MAX_RANGE     0.8       // 80 cm
#define ULTRASSOUND_ANALOG_LSB    (3.3 / 65535.0)

#define ULTRASSONIC_ANGULAR_COEF (1.21 / 19.86)
#define ULTRASSONIC_LINEAR_COEF  -25.0

// Laser sensors
#define LASER_FIELD_OF_VIEW 0.00872665  // 0.5 degrees
#define LASER_MIN_RANGE     0.0         // 0 m
#define LASER_MAX_RANGE     40.0        // 40 m
