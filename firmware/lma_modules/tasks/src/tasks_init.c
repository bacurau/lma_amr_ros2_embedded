#include "tasks_init.h"

#include "shared_data.h"

// Data for mpmc
static batteryStruct battery;
static motorsCurrentStruct motors_current;
static laserSensorsStruct laser_sensors;
static ultrassonicSensorsStruct ultrassonic_sensors;
static tempSensorsStruct temp_sensors;
static encoderStruct encoder;

//

void tasks_init() {
  mpmc_init(&battery_mpmc, (void *)&battery);
  mpmc_init(&motors_mpmc, (void *)&motors_current);
  mpmc_init(&laser_mpmc, (void *)&laser_sensors);
  mpmc_init(&ultrassonic_sensors_mpmc, (void *)&ultrassonic_sensors);
  mpmc_init(&temp_sensors_mpmc, (void *)&temp_sensors);
  mpmc_init(&encoder_mpmc, (void *)&encoder);
}