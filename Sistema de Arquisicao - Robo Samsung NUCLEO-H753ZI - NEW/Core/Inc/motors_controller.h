/*
 * motors_control.h
 *
 *  Created on: 8 de jul de 2021
 *      Author: bacurau
 */

#ifndef INC_MOTORS_CONTROLLER_H_
#define INC_MOTORS_CONTROLLER_H_

#include "main.h"
#include "shared_data.h"

char motorsInit (UART_HandleTypeDef *UARTLeftMotor, UART_HandleTypeDef *UARTRightMotor, DAC_HandleTypeDef *hdac,
				GPIO_TypeDef *leftMotorEN_GPIO, uint16_t leftMotorEN_Pin, GPIO_TypeDef *leftMotorDIR_GPIO, uint16_t leftMotorDIR_Pin,
				GPIO_TypeDef *rightMotorEN_GPIO, uint16_t rightMotorEN_Pin, GPIO_TypeDef *rightMotorDIR_GPIO, uint16_t rightMotorDIR_Pin);

char motorsControl (double leftWheelVelocity, double righttWheelVelocity, unsigned int command);

char motorsInitEncoder (TIM_HandleTypeDef *htim);

char motorsReadEncoder (encoderStruct *encoderData);

char motorsFree ();


#endif /* INC_MOTORS_CONTROLLER_H_ */
