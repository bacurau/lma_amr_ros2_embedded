/*
 * LM75.c
 *
 *  Created on: Feb 28, 2022
 *      Author: rodri
 */
#include "LM75.h"

#include "i2c.h"
#include "cmsis_os.h"

uint8_t LM75_TEMP_REGISTER = 0x00;
char LM75_ADDRS[] = {0x48, 0x49, 0x50, 0x51};
I2C_HandleTypeDef *LM75i2cAddr;

char LM75Init (I2C_HandleTypeDef *hi2c)
{
	LM75i2cAddr = hi2c;

	return (LM75Checki2c());
}

float LM75Read (char LM75Address)
{
	unsigned char ucTemperature[2];
	unsigned short usCont;
	LM_75_uc_s_union ucUsAux;
	float fTemp;
	char eightBitLM75Address = LM75Address<<1;

	if(HAL_I2C_Master_Transmit_DMA(LM75i2cAddr, eightBitLM75Address, &LM75_TEMP_REGISTER, 1) != HAL_OK)
		return -1;

	usCont = 0;
	while(HAL_I2C_GetState(LM75i2cAddr) != HAL_I2C_STATE_READY)
	{
		if(usCont++ == LM75_COMM_TIMEOUT)
		  return -1;
		osDelay(1);
	}

	if(HAL_I2C_Master_Receive_DMA(LM75i2cAddr, eightBitLM75Address, ucTemperature, 2) != HAL_OK)
		return -1;

	usCont = 0;
	while(HAL_I2C_GetState(LM75i2cAddr) != HAL_I2C_STATE_READY)
	{
		if(usCont++ == LM75_COMM_TIMEOUT)
		  return -1;
		osDelay(1);
	}

	ucUsAux.ui8[1] = ucTemperature[0];
	ucUsAux.ui8[0] = ucTemperature[1];
    fTemp = (ucUsAux.ui16>> 5) * TEMPERATURE_LSB;
    return fTemp;
}

char LM75readAll(float * fTemperatures)
{
	unsigned char ucCont;

	for(ucCont=0; ucCont < NUMBER_LM75; ucCont++)
	{
		fTemperatures[ucCont] = LM75Read(LM75_ADDRS[ucCont]);
		if(fTemperatures[ucCont] == -1)
			return -1;
	}
	return 0;
}

char LM75Checki2c()
{
	unsigned char ucCont;
	char cError=0;

	for(ucCont=0; ucCont < NUMBER_LM75; ucCont++)
	{
		if(HAL_I2C_Master_Transmit(LM75i2cAddr, (LM75_ADDRS[ucCont] << 1), &LM75_TEMP_REGISTER, 1, LM75_COMM_TIMEOUT) != HAL_OK)
			cError = -1;
	}
	return cError;
}
