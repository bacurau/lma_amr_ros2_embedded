/*
 * LM75.h
 *
 *  Created on: Feb 28, 2022
 *      Author: rodri
 */

#ifndef INC_LM75_H_
#define INC_LM75_H_

#include "stm32h7xx_hal.h"

#define LM75_ADDRESS 				(0x48 + 0x00)
#define LM75_COMM_TIMEOUT           1
#define TEMPERATURE_LSB 			0.125
#define NUMBER_LM75      			1

typedef union
{
   unsigned char ui8[2];
   short ui16;
} LM_75_uc_s_union;

char LM75Init (I2C_HandleTypeDef *hi2c);
float LM75Read (char LM75Address);
char LM75readAll(float * fTemperatures);
char LM75Checki2c();

#endif /* INC_LM75_H_ */
