/*
 * INA219.c
 *
 *  Created on: Feb 28, 2022
 *      Author: rodri
 */
#include "INA219.h"

#include "i2c.h"
#include "cmsis_os.h"

I2C_HandleTypeDef *INA219i2cAddr;
uint8_t INA219_SHUNT_VOLTAGE = 0x01, INA219_BUS_VOLTAGE = 0x02, INA219_POWER = 0x03, INA219_CURRENT = 0x04, INA219_CALIBRATION = 0x05;
char INA219_ADDRS[] = {0x40, 0x41, 0x42, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4A, 0x4B, 0x4C, 0x4D, 0x4E, 0x4F};
float INA219_SHUNT[] = {0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1};

char INA219Init (I2C_HandleTypeDef *hi2c)
{
	//unsigned char ucCont;
	//unsigned short sCal[NUMBER_INA219];
	INA219i2cAddr = hi2c;
	//INA219_uc_us_union calibrationUnion;
	//unsigned char ucAux;

	/*for(ucCont=0; ucCont < NUMBER_INA219; ucCont++)
	{
		float fCurrentLSB = (0.320/INA219_SHUNT[ucCont])/32768; //Maximum Expected Current/2^15
		calibrationUnion.ui16 = (unsigned short)((0.04096/(fCurrentLSB*INA219_SHUNT[ucCont])));
		// inverting calibrationUnion bytes
		ucAux = calibrationUnion.ui8[0];
		calibrationUnion.ui8[0] = calibrationUnion.ui8[1];
		calibrationUnion.ui8[1] = ucAux;
		if(HAL_I2C_Mem_Write(INA219i2cAddr, (INA219_ADDRS[ucCont] << 1), INA219_CALIBRATION, 1, (uint8_t *)calibrationUnion.ui8, 2, INA219_COMM_TIMEOUT) != HAL_OK)
			return -1;
	}*/


	return (INA219Checki2c());
}

float INA219ReadVoltage (char INA219Address)
{
	unsigned short usCont;
	unsigned char ucVoltage[2];
	INA219_uc_s_union ucUsAux;

	float fVol;

	HAL_I2C_Master_Transmit_DMA(INA219i2cAddr, (INA219Address << 1), &INA219_BUS_VOLTAGE, 1);

	usCont = 0;
	while(HAL_I2C_GetState(INA219i2cAddr) != HAL_I2C_STATE_READY)
	{
		if(usCont++ == INA219_COMM_TIMEOUT)
		  return -1;
		osDelay(1);
	}

	HAL_I2C_Master_Receive_DMA(INA219i2cAddr, (INA219_ADDRESS << 1), ucVoltage, 2);

	usCont = 0;
	while(HAL_I2C_GetState(INA219i2cAddr) != HAL_I2C_STATE_READY)
	{
		if(usCont++ == INA219_COMM_TIMEOUT)
		  return -1;
		osDelay(1);
	}

	ucUsAux.ui8[1] = ucVoltage[0];
	ucUsAux.ui8[0] = ucVoltage[1];
	fVol = (ucUsAux.ui16>>3) * 0.004; // 1LSB=4mV
	return fVol;
}

float INA219ReadCurrent (char INA219Address, float INA219Shunt)
{
	unsigned short usCont;
	unsigned char ucCurrent[2];
	INA219_uc_s_union ucUsAux;
	float fCur;

	HAL_I2C_Master_Transmit_DMA(INA219i2cAddr, (INA219Address << 1), &INA219_SHUNT_VOLTAGE, 1);

	usCont = 0;
	while(HAL_I2C_GetState(INA219i2cAddr) != HAL_I2C_STATE_READY)
	{
		if(usCont++ == INA219_COMM_TIMEOUT)
		  return -1;
		osDelay(1);
	}

	HAL_I2C_Master_Receive_DMA(INA219i2cAddr, (INA219_ADDRESS << 1), ucCurrent, 2);

	usCont = 0;
	while(HAL_I2C_GetState(INA219i2cAddr) != HAL_I2C_STATE_READY)
	{
		if(usCont++ == INA219_COMM_TIMEOUT)
		  return -1;
		osDelay(1);
	}

	ucUsAux.ui8[1] = ucCurrent[0];
	ucUsAux.ui8[0] = ucCurrent[1];
	fCur = ucUsAux.ui16 / INA219Shunt * 0.00001; // resistor Shunt em Ohm e o PGA=8 -> 1LSB=10uV
	return fCur;
}

float INA219ReadPower (char INA219Address, float INA219Shunt)
{
	unsigned short usCont;
	unsigned char ucPower[2];
	INA219_uc_s_union ucUsAux;

	HAL_I2C_Master_Transmit_DMA(INA219i2cAddr, (INA219Address << 1), &INA219_POWER, 1);

	usCont = 0;
	while(HAL_I2C_GetState(INA219i2cAddr) != HAL_I2C_STATE_READY)
	{
		if(usCont++ == INA219_COMM_TIMEOUT)
		  return -1;
		osDelay(1);
	}

	HAL_I2C_Master_Receive_DMA(INA219i2cAddr, (INA219_ADDRESS << 1), ucPower, 2);

	usCont = 0;
	while(HAL_I2C_GetState(INA219i2cAddr) != HAL_I2C_STATE_READY)
	{
		if(usCont++ == INA219_COMM_TIMEOUT)
		  return -1;
		osDelay(1);
	}

	ucUsAux.ui8[1] = ucPower[0];
	ucUsAux.ui8[0] = ucPower[1];

	float fPowerLSB = 20*((0.320/INA219Shunt)/32768); //20x maximum expected current/2^15

	return (ucUsAux.ui16 * fPowerLSB);


}

char INA219readAll(INA219Struct *INA219Readings)
{
	unsigned char ucCont;

	for(ucCont=0; ucCont < NUMBER_INA219; ucCont++)
	{
		INA219Readings[ucCont].fCurrent = INA219ReadCurrent(INA219_ADDRS[ucCont], INA219_SHUNT[ucCont]);
		if(INA219Readings[ucCont].fCurrent == -1)
			return -1;

		INA219Readings[ucCont].fVoltage = INA219ReadVoltage(INA219_ADDRS[ucCont]);
		if(INA219Readings[ucCont].fVoltage == -1)
			return -1;

		/*INA219Readings[ucCont].fPower = INA219ReadPower(INA219_ADDRS[ucCont], INA219_SHUNT[ucCont]);
		if(INA219Readings[ucCont].fPower == -1)
			return -1;*/
	}
	return 0;
}

char INA219Checki2c()
{

	unsigned char ucCont;

	for(ucCont=0; ucCont < NUMBER_INA219; ucCont++)
	{
		if(HAL_I2C_Master_Transmit(INA219i2cAddr, (INA219_ADDRS[ucCont] << 1), &INA219_SHUNT_VOLTAGE, 1, INA219_COMM_TIMEOUT) != HAL_OK)
			return -1;
	}
	return 0;
}
