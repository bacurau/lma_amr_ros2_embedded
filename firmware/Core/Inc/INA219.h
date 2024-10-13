/*
 * INA219.h
 *
 *  Created on: Feb 28, 2022
 *      Author: rodri
 */

#ifndef INC_INA219_H_
#define INC_INA219_H_

#include "stm32h7xx_hal.h"

#define INA219_ADDRESS 				(0x40 + 0x00)
#define INA219_COMM_TIMEOUT         1
#define NUMBER_INA219      			12

typedef struct
{
	float fVoltage;
	float fCurrent;
	//float fPower;
}INA219Struct;

typedef union
{
   unsigned char ui8[2];
   short ui16;
} INA219_uc_s_union;

typedef union
{
   unsigned char ui8[2];
   unsigned short ui16;
} INA219_uc_us_union;


char INA219Init (I2C_HandleTypeDef *hi2c);
float INA219ReadVoltage (char INA219Address);
float INA219ReadCurrent (char INA219Address, float INA219Shunt);
float INA219ReadPower (char INA219Address, float INA219Shunt);
char INA219readAll(INA219Struct *INA219Readings);
char INA219Checki2c();

#endif /* INC_INA219_H_ */
