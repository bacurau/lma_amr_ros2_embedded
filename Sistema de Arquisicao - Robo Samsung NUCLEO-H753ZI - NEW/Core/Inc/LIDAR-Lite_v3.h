/*
 * LIDAR-Lite_v3.h
 *
 *  Created on: Feb 1, 2022
 *      Author: bacurau
 */

#ifndef INC_LIDAR_LITE_V3_H_
#define INC_LIDAR_LITE_V3_H_

#include "stm32h7xx_hal.h"


#define LIDAR_DEFAULT_ADDR 0x62

#define NUMBER_LIDAR_LITE  8

#define LIDAR_COMM_TIMEOUT 1


char lidar_init(I2C_HandleTypeDef *hi2c, char mode, char lidarliteAddress);

char lidar_setI2Caddr(char newAddress, char disableDefault, char lidarliteAddress);

char lidar_setI2Caddr_serial(char newAddress, char disableDefault, char lidarliteAddress, unsigned char * serial);

char lidar_setI2Caddr_all(char disableDefault);

char lidar_reset(I2C_HandleTypeDef *hi2c, char lidarliteAddress);

int lidar_distance(char biasCorrection, char offset, char lidarliteAddress);

char lidar_distance_all(char biasCorrection, int * dists);

char lidar_check_i2c();

char lidar_getI2CID(unsigned char * id);

#endif /* INC_LIDAR_LITE_V3_H_ */
