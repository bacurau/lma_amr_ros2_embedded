/*
 * LIDAR-Lite_v3.c
 *
 *  Created on: Feb 1, 2022
 *      Author: bacurau
 */

#include "LIDAR-Lite_v3.h"

#include "i2c.h"
#include "cmsis_os.h"

I2C_HandleTypeDef *LIDARi2cAddr;

char LIDAR_LITE_ADDRS[] = {0x64, 0x66, 0x68, 0x70, 0x72, 0x74, 0x76, 0x78};

unsigned char LIDAR_LITE_UNIT_ID[][2] =    {{0x28, 0x28},
											{0x28, 0x52},
											{0x28, 0x36},
											{0x28, 0x78},
											{0x28, 0x2c},
											{0x28, 0x1c},
											{0x28, 0x32},
											{0x28, 0x5c}};

char LIDAR_LITE_OFFSET[] = {10, 10, 10, 10, 10, 10, 10, 10};

/*----------Initialize the device---------*/
char lidar_init(I2C_HandleTypeDef *hi2c, char mode, char lidarliteAddress)
{

	unsigned char cmd[1];
	char eightBitLidarliteAddress = lidarliteAddress<<1;
	LIDARi2cAddr = hi2c;

	cmd[0]=0x04;
	if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress ,0x00, 1, cmd,1,1000) != HAL_OK)
		return -1;


	switch (mode)
	{
		case 0: // Default mode, balanced performance
		  cmd[0]=0x80; // Default
		  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x02, 1, cmd,1,1000) != HAL_OK)
			  return -1;
		  cmd[0]=0x08; // Default
		  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x04, 1, cmd,1,1000) != HAL_OK)
			  return -1;
		  cmd[0]=0x00; // Default
		  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x1c, 1, cmd,1,1000) != HAL_OK)
			  return -1;
		break;

		case 1: // Short range, high speed
		  cmd[0]=0x1d;
		  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x02, 1, cmd,1,1000) != HAL_OK)
			  return -1;
		  cmd[0]=0x08; // Default
		  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x04, 1, cmd,1,1000) != HAL_OK)
			  return -1;
		  cmd[0]=0x00; // Default
		  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x1c, 1, cmd,1,1000) != HAL_OK)
			  return -1;
		break;

		case 2: // Default range, higher speed short range
		  cmd[0]=0x80; // Default
		  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x02, 1, cmd,1,1000) != HAL_OK)
			  return -1;
		  cmd[0]=0x00;
		  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x04, 1, cmd,1,1000) != HAL_OK)
			  return -1;
		  cmd[0]=0x00; // Default
		  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x1c, 1, cmd,1,1000) != HAL_OK)
			  return -1;
		break;

		case 3: // Maximum range
		  cmd[0]=0xff;
		  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x02, 1, cmd,1,1000) != HAL_OK)
			  return -1;
		  cmd[0]=0x08; // Default
		  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x04, 1, cmd,1,1000) != HAL_OK)
			  return -1;
		  cmd[0]=0x00; // Default
		  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x1c, 1, cmd,1,1000)  != HAL_OK)
			  return -1;
		break;

		case 4: // High sensitivity detection, high erroneous measurements
		  cmd[0]=0x80; // Default
		  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x02, 1, cmd,1,1000) != HAL_OK)
			  return -1;
		  cmd[0]=0x08; // Default
		  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x04, 1, cmd,1,1000) != HAL_OK)
			  return -1;
		  cmd[0]=0x80;
		  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x1c, 1, cmd,1,1000) != HAL_OK)
			  return -1;
		break;

		case 5: // Low sensitivity detection, low erroneous measurements
		  cmd[0]=0x80; // Default
		  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x02, 1, cmd,1,1000) != HAL_OK)
			  return -1;
		  cmd[0]=0x08; // Default
		  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x04, 1, cmd,1,1000)  != HAL_OK)
			  return -1;
		  cmd[0]=0xb0;
		  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x1c, 1, cmd,1,1000)  != HAL_OK)
			  return -1;
		break;
		case 6: // Low speed, low sensitivity detection, low erroneous measurements
		  cmd[0]=0xff;
		  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x02, 1, cmd,1,1000) != HAL_OK)
			  return -1;
		  cmd[0]=0x08; // Default
		  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x04, 1, cmd,1,1000) != HAL_OK)
			  return -1;
		  cmd[0]=0xb0;
		  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x1c, 1, cmd,1,1000)  != HAL_OK)
			  return -1;
		break;
		case 7: // Low speed, VERY low sensitivity detection, low erroneous measurements
		  cmd[0]=0xff;
		  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x02, 1, cmd,1,1000) != HAL_OK)
			  return -1;
		  cmd[0]=0x08; // Default
		  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x04, 1, cmd,1,1000) != HAL_OK)
			  return -1;
		  cmd[0]=0xd0;
		  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x1c, 1, cmd,1,1000) != HAL_OK)
			  return -1;
		break;
	}
	return 0;
}

/*------------------------------------------------------------------------------
  Set I2C Address
  Set Alternate I2C Device Address. See Operation Manual for additional info.
  Parameters
  ------------------------------------------------------------------------------
  newAddress: desired secondary I2C device address
  disableDefault: a non-zero value here means the default 0x62 I2C device
    address will be disabled.
  lidarliteAddress: Default 0x62. Fill in new address here if changed. See
    operating manual for instructions.
------------------------------------------------------------------------------*/
char lidar_setI2Caddr(char newAddress, char disableDefault, char lidarliteAddress)
{
  unsigned char dataBytes[2];
  unsigned char cmd[1];
  char eightBitLidarliteAddress = lidarliteAddress<<1;

  // Read UNIT_ID serial number bytes and write them into I2C_ID byte locations
  cmd[0] = 0x16 |0x80;
  if(HAL_I2C_Master_Transmit(LIDARi2cAddr,eightBitLidarliteAddress,cmd,1,1000) != HAL_OK)
    return -1;
  if(HAL_I2C_Master_Receive(LIDARi2cAddr, eightBitLidarliteAddress, dataBytes,2,1000) != HAL_OK)
	return -1;
  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x18, 1, &dataBytes[0],1,1000) != HAL_OK)
	return -1;
  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x19, 1, &dataBytes[1],1,1000) != HAL_OK)
	return -1;

  // Write the new I2C device address to registers
  dataBytes[0] = newAddress;
  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x1a, 1, &dataBytes[0],1,1000) != HAL_OK)
	return -1;

  // Enable the new I2C device address using the default I2C device address
  dataBytes[0] = 0;
  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x1e, 1, &dataBytes[0],1,1000) != HAL_OK)
	return -1;

  // If desired, disable default I2C device address (using the new I2C device address)
  if (disableDefault)
  {
    dataBytes[0] = 0x08; // set bit to disable default address
    if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x1e, 1, &dataBytes[0],1,1000) != HAL_OK)
	  return -1;
  }
  return 0;
}

/*------------------------------------------------------------------------------
  Set I2C Address
  Set Alternate I2C Device Address. See Operation Manual for additional info.
  Parameters
  ------------------------------------------------------------------------------
  newAddress: desired secondary I2C device address
  disableDefault: a non-zero value here means the default 0x62 I2C device
    address will be disabled.
  lidarliteAddress: Default 0x62. Fill in new address here if changed. See
    operating manual for instructions.
  serial: Two bits UNIT_ID. See operating manual for instructions.
------------------------------------------------------------------------------*/
char lidar_setI2Caddr_serial(char newAddress, char disableDefault, char lidarliteAddress, unsigned char * serial)
{
  unsigned char dataBytes[2];
  char eightBitLidarliteAddress = lidarliteAddress<<1;

  // Write the UNIT_ID serial number to unlock
  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x18, 1, &serial[0],1,1000) != HAL_OK)
	return -1;
  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x19, 1, &serial[1],1,1000) != HAL_OK)
	return -1;

  // Write the new I2C device address to registers
  dataBytes[0] = newAddress;
  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x1a, 1, &dataBytes[0],1,1000) != HAL_OK)
	return -1;

  // Enable the new I2C device address using the default I2C device address
  dataBytes[0] = 0;
  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x1e, 1, &dataBytes[0],1,1000) != HAL_OK)
	return -1;

  // If desired, disable default I2C device address (using the new I2C device address)
  if (disableDefault)
  {
    dataBytes[0] = 0x08; // set bit to disable default address
    if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x1e, 1, &dataBytes[0],1,1000) != HAL_OK)
	  return -1;
  }
  return 0;
}

/*------------------------------------------------------------------------------
  Reset
  Reset device. The device reloads default register settings, including the
  default I2C address. Re-initialization takes approximately 22ms.
  Parameters
  ------------------------------------------------------------------------------
  lidarliteAddress: Default 0x62. Fill in new address here if changed. See
    operating manual for instructions.
------------------------------------------------------------------------------*/
char lidar_reset(I2C_HandleTypeDef *hi2c, char lidarliteAddress)
{
  char eightBitLidarliteAddress = lidarliteAddress<<1;
  LIDARi2cAddr = hi2c;

  if(HAL_I2C_Mem_Write(LIDARi2cAddr, eightBitLidarliteAddress,0x00, 1, (uint8_t *)0x00,1,1000) != HAL_OK)
    return -1;
  else
	return 0;
}

/*------------------------------------------------------------------------------
  Distance
  Take a distance measurement and read the result.
  Process
  ------------------------------------------------------------------------------
  1.  Write 0x04 or 0x03 to register 0x00 to initiate an aquisition.
  2.  Read register 0x01 (this is handled in the read() command)
      - if the first bit is "1" then the sensor is busy, loop until the first
        bit is "0"
      - if the first bit is "0" then the sensor is ready
  3.  Read two bytes from register 0x8f and save
  4.  Shift the first value from 0x8f << 8 and add to second value from 0x8f.
      The result is the measured distance in centimeters.
  Parameters
  ------------------------------------------------------------------------------
  biasCorrection: Default true. Take aquisition with receiver bias
    correction. If set to false measurements will be faster. Receiver bias
    correction must be performed periodically. (e.g. 1 out of every 100
    readings).
  lidarliteAddress: Default 0x62. Fill in new address here if changed. See
    operating manual for instructions.
------------------------------------------------------------------------------*/
int lidar_distance(char biasCorrection, char offset, char lidarliteAddress)
{
  unsigned char cmd[1];
  unsigned char data[2];
  int iDist;
  char eightBitLidarliteAddress = lidarliteAddress<<1;
  unsigned short usCont;

  if(biasCorrection)
  {
    // Take acquisition & correlation processing with receiver bias correction
	cmd[0] = 0x04;
  }
  else
  {
    // Take acquisition & correlation processing without receiver bias correction
	cmd[0] = 0x03;
  }


  if(HAL_I2C_Mem_Write_DMA(LIDARi2cAddr,eightBitLidarliteAddress,0x00,1,cmd,1) != HAL_OK)
  {
	return -1;
  }
  else
  {
	cmd[0] = 0x0f |0x80;
	// Wait for end of I2C transmission to start a new transmission
	usCont = 0;
	while(HAL_I2C_GetState(LIDARi2cAddr) != HAL_I2C_STATE_READY)
	{
		if(usCont++ == LIDAR_COMM_TIMEOUT)
	      return -1;
		osDelay(1);
	}
	if(HAL_I2C_Master_Transmit_DMA(LIDARi2cAddr,eightBitLidarliteAddress,cmd,1)!= HAL_OK)
		 return -1;

	// Wait for end of I2C transmission to start a reception
	usCont = 0;
	while(HAL_I2C_GetState(LIDARi2cAddr) != HAL_I2C_STATE_READY)
	{
		if(usCont++ == LIDAR_COMM_TIMEOUT)
	      return -1;
		osDelay(1);
	}
	if(HAL_I2C_Master_Receive_DMA(LIDARi2cAddr, eightBitLidarliteAddress, data,2) != HAL_OK)
		return -1;

	// Wait for end of I2C reception to read data
	usCont = 0;
	while(HAL_I2C_GetState(LIDARi2cAddr) != HAL_I2C_STATE_READY)
	{
		if(usCont++ == LIDAR_COMM_TIMEOUT)
	      return -1;
		osDelay(1);
	}
	iDist =((data[0]<<8)|(data[1])) - offset;
  }

  if(iDist < 0)
	  iDist = 0;

  return(iDist);
}

char lidar_setI2Caddr_all(char disableDefault)
{
	unsigned char cont;
	char error=0;

	for(cont=0; cont < NUMBER_LIDAR_LITE; cont++)
	{
		if(lidar_setI2Caddr_serial(LIDAR_LITE_ADDRS[cont], disableDefault, LIDAR_DEFAULT_ADDR, &LIDAR_LITE_UNIT_ID[cont][0]) == -1)
			 error=-1;
	}
	return error;
}

char lidar_distance_all(char biasCorrection, int * dists)
{
	unsigned char cont;
	char error=0;

	for(cont=0; cont < NUMBER_LIDAR_LITE; cont++)
	{
		dists[cont] = lidar_distance(biasCorrection, LIDAR_LITE_OFFSET[cont], LIDAR_LITE_ADDRS[cont]);
		if(dists[cont] == -1)
			error=-1;
	}
	return error;
}

char lidar_check_i2c()
{
	unsigned char cmd[1];
	unsigned char data[1];
	unsigned char cont;
	char error=0;

	for(cont=0; cont < NUMBER_LIDAR_LITE; cont++)
	{
		cmd[0] = 0x01;
		if(HAL_I2C_Master_Transmit(LIDARi2cAddr,LIDAR_LITE_ADDRS[cont]<<1,cmd,1, LIDAR_COMM_TIMEOUT) != HAL_OK)
			error=-1;

		if(HAL_I2C_Master_Receive(LIDARi2cAddr, LIDAR_LITE_ADDRS[cont]<<1, data,1, LIDAR_COMM_TIMEOUT) != HAL_OK)
			error=-1;

		//if(data[0] & 0x40)
		//	error=-1;
	}

	return error;
}


char lidar_getI2CID(unsigned char * id)
{
  unsigned char cmd[1];
  char eightBitLidarliteAddress = LIDAR_DEFAULT_ADDR<<1;

  // Read UNIT_ID serial number bytes and write them into I2C_ID byte locations
  cmd[0] = 0x16 |0x80;
  if(HAL_I2C_Master_Transmit(LIDARi2cAddr,eightBitLidarliteAddress,cmd,1,1000) != HAL_OK)
    return -1;
  if(HAL_I2C_Master_Receive(LIDARi2cAddr, eightBitLidarliteAddress, id,2,1000) != HAL_OK)
	return -1;

  return 0;
}
