#include "tasks_init.h"

#include "shared_data.h"

// Data for mpmc
static laserSensorsStruct static_laser_sensors_struct;
//

void tasks_init() { mpmc_init(&laser_mpmc, (void *)&static_laser_sensors_struct); }