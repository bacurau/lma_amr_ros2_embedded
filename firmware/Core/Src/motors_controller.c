/*
 * motors_control.c
 *
 *  Created on: 8 de jul de 2021
 *      Author: bacurau
 */

#include "motors_controller.h"
#include "main.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "tim.h"

UART_HandleTypeDef *leftMotorUART;
UART_HandleTypeDef *rightMotorUART;
DAC_HandleTypeDef *motorsDAC;
GPIO_TypeDef *leftMotor_EN_GPIO;
uint16_t leftMotor_EN_Pin;
GPIO_TypeDef *leftMotor_DIR_GPIO;
uint16_t leftMotor_DIR_Pin;
GPIO_TypeDef *rightMotor_EN_GPIO;
uint16_t rightMotor_EN_Pin;
GPIO_TypeDef *rightMotor_DIR_GPIO;
uint16_t rightMotor_DIR_Pin;

extern encoderStruct encoder_struct;
extern TIM_HandleTypeDef htim7;


/* Definitions for leftMotorMutex */
extern osMutexId_t leftMotorMutexHandle;

/* Definitions for rightMotorMutex */
extern osMutexId_t rightMotorMutexHandle;

char motorsInit (UART_HandleTypeDef *UARTLeftMotor, UART_HandleTypeDef *UARTRightMotor, DAC_HandleTypeDef *hdac,
		GPIO_TypeDef *leftMotorEN_GPIO, uint16_t leftMotorEN_Pin, GPIO_TypeDef *leftMotorDIR_GPIO, uint16_t leftMotorDIR_Pin,
		GPIO_TypeDef *rightMotorEN_GPIO, uint16_t rightMotorEN_Pin, GPIO_TypeDef *rightMotorDIR_GPIO, uint16_t rightMotorDIR_Pin)
{
	// Defines the motors UART ports
	leftMotorUART  = UARTLeftMotor;
	rightMotorUART = UARTRightMotor;

	// Init the UART reception
	//HAL_UART_Receive_IT(leftMotorUART, &it_data1, 1);
	//HAL_UART_Receive_IT(rightMotorUART, &it_data2, 1);

	// Defines the motors dac channes
	motorsDAC = hdac;
	HAL_DAC_Start(motorsDAC,DAC_CHANNEL_1);
	HAL_DAC_Start(motorsDAC,DAC_CHANNEL_2);
	HAL_DAC_SetValue(motorsDAC, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 0);
	HAL_DAC_SetValue(motorsDAC, DAC_CHANNEL_2, DAC_ALIGN_12B_R, 0);

	// Defines the motos digital pins
	leftMotor_EN_GPIO = leftMotorEN_GPIO;
	leftMotor_EN_Pin = leftMotorEN_Pin;
	leftMotor_DIR_GPIO = leftMotorDIR_GPIO;
	leftMotor_DIR_Pin = leftMotorDIR_Pin;
	rightMotor_EN_GPIO = rightMotorEN_GPIO;
	rightMotor_EN_Pin = rightMotorEN_Pin;
	rightMotor_DIR_GPIO = rightMotorDIR_GPIO;
	rightMotor_DIR_Pin = rightMotorDIR_Pin;


	//TODO: if necessary, send error message
	return 0;
}

char motorsControl (double leftWheelVelocity, double rightWheelVelocity, unsigned int command)
{
	char cLeftMotorCommand[32];
	char cRightMotorCommand[32];
	int iLeftMotorVelocity, iRightMotorVelocity;
	unsigned char ucCheckSum=0, ucCount;
	unsigned char ucCommandSize;
	//HAL_StatusTypeDef ret;

	// Digital controller

	switch(command)
	{
		case RUN_CMD:
			iLeftMotorVelocity = (int)((leftWheelVelocity * GEARBOX_RATIO * (32768.0/100))/(2*3.14));// * INTEGER_RATIO);
			iLeftMotorVelocity *= (-1); // motor roda no sentido horário com valor positivo

			if (iLeftMotorVelocity > 22500)
				iLeftMotorVelocity = 22500;

			if (iLeftMotorVelocity < -22500)
				iLeftMotorVelocity = -22500;

			sprintf(cLeftMotorCommand, "<1,%+06d> ", iLeftMotorVelocity);

			ucCheckSum = 0;
			for(ucCount=0; ucCount < 10; ucCount++)
				ucCheckSum += (unsigned char) cLeftMotorCommand[ucCount];

			cLeftMotorCommand[10] = ucCheckSum;


			iRightMotorVelocity = (int)((rightWheelVelocity * GEARBOX_RATIO * (32768.0/100))/(2*3.14));// * INTEGER_RATIO);
			if (iRightMotorVelocity > 22500)
				iRightMotorVelocity = 22500;

			if (iRightMotorVelocity < -22500)
				iRightMotorVelocity = -22500;


			sprintf(cRightMotorCommand, "<1,%+06d> ", iRightMotorVelocity);
			ucCheckSum=0;
			for(ucCount=0; ucCount < 10; ucCount++)
				ucCheckSum += (unsigned char) cRightMotorCommand[ucCount];

			cRightMotorCommand[10] = ucCheckSum;

			ucCommandSize = 11;
			break;
		case FREE_CMD:
			sprintf(cLeftMotorCommand, "<2,0> ");
			sprintf(cRightMotorCommand, "<2,0> ");

			ucCheckSum=0;
			for(ucCount=0; ucCount < 5; ucCount++)
				ucCheckSum += (unsigned char) cLeftMotorCommand[ucCount];
			cLeftMotorCommand[5] = ucCheckSum;
			cRightMotorCommand[5] = ucCheckSum;
			ucCommandSize = 6;
			break;
		case STOP_CMD:
			sprintf(cLeftMotorCommand, "<3,0> ");
			sprintf(cRightMotorCommand, "<3,0> ");

			ucCheckSum=0;
			for(ucCount=0; ucCount < 5; ucCount++)
				ucCheckSum += (unsigned char) cLeftMotorCommand[ucCount];
			cLeftMotorCommand[5] = ucCheckSum;
			cRightMotorCommand[5] = ucCheckSum;
			ucCommandSize = 6;
			break;
	}


	/* At some point the task wants to perform a long operation
	 during which it does not want to get swapped out.  It cannot
	 use taskENTER_CRITICAL ()/taskEXIT_CRITICAL () as the length
	 of the operation may cause interrupts to be missed -
	 including the ticks.

	 Prevent the RTOS kernel swapping out the task. */
	 vTaskSuspendAll();

	 //HAL_UART_Transmit_DMA(leftMotorUART, (unsigned char *) cLeftMotorCommand, ucCommandSize);
	 HAL_UART_Transmit_IT(leftMotorUART, (unsigned char *) cLeftMotorCommand, ucCommandSize);
	 HAL_UART_Transmit_DMA(rightMotorUART, (unsigned char *) cRightMotorCommand, ucCommandSize);

	 /* The operation is complete.  Restart the RTOS kernel.  We want to force
	 a context switch - but there is no point if resuming the scheduler
	 caused a context switch already. */
	 if( !xTaskResumeAll () )
	 {
		  taskYIELD ();
	 }


	//HAL_UART_Transmit(leftMotorUART, (unsigned char *) cLeftMotorCommand, 11,100);
	//HAL_UART_Transmit(rightMotorUART, (unsigned char *) cRightMotorCommand, 11,100);

	/*HAL_UART_Transmit(leftMotorUART, (unsigned char *) cLeftMotorCommand, 10,100);
	HAL_UART_Transmit(rightMotorUART, (unsigned char *) cRightMotorCommand, 10,100);

	HAL_UART_Transmit(&leftMotorUART[10], (unsigned char *) cLeftMotorCommand, 1,100);
	HAL_UART_Transmit(&rightMotorUART[10], (unsigned char *) cRightMotorCommand, 1,100);*/

	/*while(1)
	{

		if(leftMotorUART->gState == HAL_UART_STATE_READY)
		{
			osMutexAcquire(leftMotorMutexHandle, osWaitForever);
			ret = HAL_UART_Transmit_DMA(leftMotorUART, (unsigned char *) cLeftMotorCommand, 11);
			while (ret == HAL_OK && leftMotorUART->gState != HAL_UART_STATE_READY){
				//osDelay(1);
			}
			osMutexRelease(leftMotorMutexHandle);
			break;
		}
		else
		{
			//osDelay(1);
		}
	}

	//HAL_UART_Transmit(rightMotorUART, (unsigned char *) cRightMotorCommand, strlen(cRightMotorCommand),100);
	while(1)
	{
		if(rightMotorUART->gState == HAL_UART_STATE_READY)
		{
			osMutexAcquire(rightMotorMutexHandle, osWaitForever);
			ret = HAL_UART_Transmit_DMA(rightMotorUART, (unsigned char *) cRightMotorCommand, 11);
			while (ret == HAL_OK && rightMotorUART->gState != HAL_UART_STATE_READY){
				//osDelay(1);
			}
			osMutexRelease(rightMotorMutexHandle);
			break;
		}
		else
		{
			//osDelay(1);
		}
	}*/

	// Analog controller
	if(SEND_ANALOG_COMMANDS)
	{
		// Left motor
		/*if(leftWheelVelocity == 0)
		{
			HAL_GPIO_WritePin(leftMotor_EN_GPIO,leftMotor_EN_Pin,BREAK); //stop left motor
			HAL_DAC_SetValue(motorsDAC, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 0); //set DAC1 - Channel 1 voltage as zero
		}
		else
		{
			int iLMotorPower = (int)round(leftWheelVelocity * MOTOR_DAC_FACTOR);
			char cLrotationSense;

			// sets rotation sense to CW or CCW and sets the motorPower to a positive value equal or smaller than 4095
			if (iLMotorPower >= 0)
			{
				cLrotationSense = CCW;
				iLMotorPower = iLMotorPower <= 4095 ? iLMotorPower: 4095; // saturates the iLMotorPower in 4095
			}
			else
			{
				cLrotationSense = CW;
				iLMotorPower = -iLMotorPower <= 4095 ? -iLMotorPower: 4095; // saturates the iLMotorPower in 4095
			}

			HAL_GPIO_WritePin(leftMotor_EN_GPIO,leftMotor_EN_Pin,RUN); //run left motor
			HAL_GPIO_WritePin(leftMotor_DIR_GPIO,leftMotor_DIR_Pin,cLrotationSense); //set rotation sense left motor
			HAL_DAC_SetValue(motorsDAC, DAC_CHANNEL_1, DAC_ALIGN_12B_R, (uint32_t)iLMotorPower); //set DAC1 - Channel 1 voltage
		}

		// Right motor
		if(rightWheelVelocity == 0)
		{
			HAL_GPIO_WritePin(rightMotor_EN_GPIO,rightMotor_EN_Pin,BREAK); //stop right motor
			HAL_DAC_SetValue(motorsDAC, DAC_CHANNEL_2, DAC_ALIGN_12B_R, 0); //set DAC1 - Channel 2 voltage as zero
		}
		else
		{
			int iRMotorPower = (int)round(rightWheelVelocity * MOTOR_DAC_FACTOR);
			char cRrotationSense;

			// sets rotation sense to CW or CCW and sets the motorPower to a positive value equal or smaller than 4095
			if (iRMotorPower >= 0)
			{
				cRrotationSense = CW;
				iRMotorPower = iRMotorPower <= 4095 ? iRMotorPower: 4095; // saturates the iRMotorPower in 4095
			}
			else
			{
				cRrotationSense = CCW;
				iRMotorPower = -iRMotorPower <= 4095 ? -iRMotorPower: 4095; // saturates the iRMotorPower in 4095
			}

			HAL_GPIO_WritePin(rightMotor_EN_GPIO,rightMotor_EN_Pin,RUN); //run right motor
			HAL_GPIO_WritePin(rightMotor_DIR_GPIO,rightMotor_DIR_Pin,cRrotationSense); //set rotation sense right motor
			HAL_DAC_SetValue(motorsDAC, DAC_CHANNEL_2, DAC_ALIGN_12B_R, (uint32_t)iRMotorPower); //set DAC1 - Channel 2 voltage
		}*/
	}

	//TODO: if necessary, send error message
	return 0;
}

char motorsInitEncoder (TIM_HandleTypeDef  *htim)
{
	HAL_TIM_Base_Start_IT(htim);
	return 0;
}

char motorsReadEncoder (encoderStruct *encoderData)
{
	unsigned int uiTimestampMs=0, uiPassedTime;
	static unsigned int uiLastTimestampMs=0;
	static unsigned short int usLastEncoderCounterL=0, usLastEncoderCounterR=0;
	unsigned short int usEncoderCounterL=0, usEncoderCounterR=0;

	// Get data from encoders
	// get the timestamp in miliseconds from Timer 2
	uiTimestampMs = __HAL_TIM_GET_COUNTER(&htim2);

	// calculate passed time
	uiPassedTime =  uiTimestampMs - uiLastTimestampMs;
	uiLastTimestampMs = uiTimestampMs;

	/* At some point the task wants to perform a long operation
	 during which it does not want to get swapped out.  It cannot
	 use taskENTER_CRITICAL ()/taskEXIT_CRITICAL () as the length
	 of the operation may cause interrupts to be missed -
	 including the ticks.

	 Prevent the RTOS kernel swapping out the task. */
	 vTaskSuspendAll();
	// get encoders count
	usEncoderCounterL = __HAL_TIM_GET_COUNTER(&htim1);
	usEncoderCounterR = __HAL_TIM_GET_COUNTER(&htim3);
	 /* The operation is complete.  Restart the RTOS kernel.  We want to force
	 a context switch - but there is no point if resuming the scheduler
	 caused a context switch already. */
	 if( !xTaskResumeAll () )
	 {
		  taskYIELD ();
	 }


	// calculate speed
	encoderData->velocityLeft = (-1) * ((short int)(usEncoderCounterL - usLastEncoderCounterL)/(float)uiPassedTime)*ENCODER_CONSTANT_VELOCITY;
	encoderData->velocityRight =  ((short int)(usEncoderCounterR - usLastEncoderCounterR)/(float)uiPassedTime)*ENCODER_CONSTANT_VELOCITY;

	// TODO: Verify this code!!
	encoderData->positionLeft -= (short int)(usEncoderCounterL - usLastEncoderCounterL)*ENCODER_CONSTANT_POSITION;
	encoderData->positionRight += (short int)(usEncoderCounterR - usLastEncoderCounterR)*ENCODER_CONSTANT_POSITION;


	// Register that the encoder was updated
	encoderData->sent = 0;

	// save last encoder count
	usLastEncoderCounterL = usEncoderCounterL;
	usLastEncoderCounterR = usEncoderCounterR;

	if(GET_ENCODER_UART)
	{
		/*char cLeftMotorCommand[32];
		char cRightMotorCommand[32];
		HAL_StatusTypeDef ret;

		// Get data from UART
		// TODO: Check command to get motor encoder data thought UART
		sprintf(cLeftMotorCommand, "m=3\r");
		while(1)
		{
			if(leftMotorUART->gState == HAL_UART_STATE_READY)
			{
				osMutexAcquire(leftMotorMutexHandle, osWaitForever);
				ret = HAL_UART_Transmit_DMA(leftMotorUART, (unsigned char *) cLeftMotorCommand, strlen(cLeftMotorCommand));
				while (ret == HAL_OK && leftMotorUART->gState != HAL_UART_STATE_READY){
					osDelay(1);
				}
				// Wait a period enough to the motor send the response
				//osDelay(1);
				// Process the response
				// The encoder information is in it_buffer1[0 - (it_tail1-1)]
				// If necessary, put the null character in the end of the sting
				//it_tail1 = '\0';
				// Convert the string to float
				//atof((char*)it_buffer1);
				// TODO: process the encoder information
				// Reset the buffer
				//it_tail1 = 0;
				osMutexRelease(leftMotorMutexHandle);
				break;
			}
			else
			{
				osDelay(1);
			}
		}

		// TODO: Check command to get motor encoder data thought UART
		sprintf(cLeftMotorCommand, "m=3 ");
		while(1)
		{
			if(rightMotorUART->gState == HAL_UART_STATE_READY)
			{
				osMutexAcquire(rightMotorMutexHandle, osWaitForever);
				ret = HAL_UART_Transmit_DMA(rightMotorUART, (unsigned char *) cRightMotorCommand, strlen(cRightMotorCommand));
				while (ret == HAL_OK && rightMotorUART->gState != HAL_UART_STATE_READY){
					osDelay(1);
				}
				// Wait a period enough to the motor send the response
				//osDelay(1);
				// Process the response
				// The encoder information is in it_buffer2[0 - (it_tail2-1)]
				// If necessary, put the null character in the end of the sting
				//it_tail2 = '\0';
				// Convert the string to float
				//atof((char*)it_buffer2);
				// TODO: process the encoder information
				// Reset the buffer
				//it_tail2 = 0;
				osMutexRelease(rightMotorMutexHandle);
				break;
			}
			else
			{
				osDelay(1);
			}
		}*/
	}

	//TODO: if necessary, send error message
	return 0;
}

char motorsFree ()
{
	char cFreeCommand[10];
	//HAL_StatusTypeDef ret;

	// Digital controller

	// TODO: Write FREE command
	sprintf(cFreeCommand, "y=0 m=2 ");

	// Send the free command to the left motor
	/*while(1)
	{
		if(leftMotorUART->gState == HAL_UART_STATE_READY)
		{
			osMutexAcquire(leftMotorMutexHandle, osWaitForever);
			ret = HAL_UART_Transmit_DMA(leftMotorUART, (unsigned char *) cFreeCommand, strlen(cFreeCommand));
			while (ret == HAL_OK && leftMotorUART->gState != HAL_UART_STATE_READY){
				osDelay(1);
			}
			osMutexRelease(leftMotorMutexHandle);
			break;
		}
		else
		{
			osDelay(1);
		}
	}

	// Send the free command to the right motor
	while(1)
	{
		if(rightMotorUART->gState == HAL_UART_STATE_READY)
		{
			osMutexAcquire(rightMotorMutexHandle, osWaitForever);
			ret = HAL_UART_Transmit_DMA(rightMotorUART, (unsigned char *) cFreeCommand, strlen(cFreeCommand));
			while (ret == HAL_OK && rightMotorUART->gState != HAL_UART_STATE_READY){
				osDelay(1);
			}
			osMutexRelease(rightMotorMutexHandle);
			break;
		}
		else
		{
			osDelay(1);
		}
	}*/

	// Analog controller
	if(SEND_ANALOG_COMMANDS)
	{
		// TODO: Desenergize the motors??
		//HAL_GPIO_WritePin(leftMotor_EN_GPIO,leftMotor_EN_Pin,RUN); //stop left motor
		//HAL_DAC_SetValue(motorsDAC, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 0); //set DAC1 - Channel 1 voltage as zero

		//HAL_GPIO_WritePin(rightMotor_EN_GPIO,rightMotor_EN_Pin,RUN); //stop right motor
		//HAL_DAC_SetValue(motorsDAC, DAC_CHANNEL_2, DAC_ALIGN_12B_R, 0); //set DAC1 - Channel 2 voltage as zero
	}

	//TODO: if necessary, send error message
	return 0;
}


// UART RX interrupt callback: put the received data into circular buffers
/*void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	if(huart == leftMotorUART)
	{
		if(it_tail1 == UART_IT_BUFFER_SIZE)
			it_tail1 = 0;

		it_buffer1[it_tail1] = it_data1;
		it_tail1++;

		HAL_UART_Receive_IT(leftMotorUART, &it_data1, 1);
	}
	else if (huart == rightMotorUART)
	{
		if(it_tail2 == UART_IT_BUFFER_SIZE)
			it_tail2 = 0;

		it_buffer2[it_tail2] = it_data2;
		it_tail2++;

		HAL_UART_Receive_IT(rightMotorUART, &it_data2, 1);
	}
}*/


