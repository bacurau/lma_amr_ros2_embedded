/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * <h2><center>&copy; Copyright (c) 2020 STMicroelectronics.
 * All rights reserved.</center></h2>
 *
 * This software component is licensed by ST under BSD 3-Clause license,
 * the "License"; You may not use this file except in compliance with the
 * License. You may obtain a copy of the License at:
 *                        opensource.org/licenses/BSD-3-Clause
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"
#include "adc.h"
#include "bdma.h"
#include "dac.h"
#include "dma.h"
#include "eth.h"
#include "i2c.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "motors_controller.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* Definitions for timerEventFlag */
extern osEventFlagsId_t timerEventFlagHandle;

/* Definitions for SensorsReadingTask */
extern osThreadId_t SensorsReadingTaskHandle;

extern short int sADC1[5], sADC2[4], sADC3[5];

/* Definitions of the IHM */
extern UART_HandleTypeDef huart5;
extern unsigned char ucIHMReceivBuff[16];
extern unsigned char ucRXBuff;
extern unsigned char ucNewCommand;

extern osThreadId_t ButtonsControllerTaskHandle;

/* Definitions for motor UART*/
#define UART_IT_BUFFER_SIZE 64

static uint8_t it_buffer1[UART_IT_BUFFER_SIZE], it_buffer2[UART_IT_BUFFER_SIZE];
static uint8_t it_data1, it_data2;
static size_t it_tail1 = 0, it_tail2 = 0;

extern UART_HandleTypeDef *leftMotorUART;
extern UART_HandleTypeDef *rightMotorUART;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int _write(int file, char *ptr, int len)
{
	if(HAL_UART_Transmit_IT(&huart3, (uint8_t*)ptr, len) != HAL_OK)
	{
		Error_Handler();
	}

	return len;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

/* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_BDMA_Init();
  MX_DMA_Init();
  MX_ETH_Init();
  MX_USART3_UART_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_ADC3_Init();
  MX_DAC1_Init();
  MX_I2C1_Init();
  MX_I2C2_Init();
  MX_I2C4_Init();
  MX_SPI1_Init();
  MX_SPI3_Init();
  MX_UART5_Init();
  MX_USART6_UART_Init();
  MX_I2C3_Init();
  MX_USART1_UART_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_TIM7_Init();
  MX_TIM2_Init();
  MX_TIM8_Init();
  MX_TIM12_Init();
  MX_TIM13_Init();
  MX_TIM16_Init();
  /* USER CODE BEGIN 2 */

  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();  /* Call init function for freertos objects (in freertos.c) */
  MX_FREERTOS_Init();

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  // Initialize the motors communication
     /*motorsInit (&huart6, &huart1, &hdac1,
    		  MOTOR1_EN_GPIO_Port, MOTOR1_EN_Pin, MOTOR1_DIR_GPIO_Port, MOTOR1_DIR_Pin,
    		  MOTOR2_EN_GPIO_Port, MOTOR2_EN_Pin, MOTOR2_DIR_GPIO_Port, MOTOR2_DIR_Pin);*/

  	while (1)
  	{
  		/*motorsControl(0.1, 0.1);
  		HAL_Delay(100);
  		// Blink the LED2 (orange) for debugging
  		HAL_GPIO_TogglePin(LD2_GPIO_Port , LD2_Pin);*/


   /*
		if(HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13)==1){
			//EIGN(W,0)\n\rZS\n\rMV\n\rVT=100000\n\rADT=100\n\rG\n\r
			//HAL_UART_Transmit(&huart1,(uint8_t*)"EIGN(W,0)\n\rZS\n\rMV\n\rVT=-400000\n\rADT=100\n\rG\n\r",60,1000);
			//HAL_UART_Transmit(&huart2,(uint8_t*)"EIGN(W,0)\n\rZS\n\rMV\n\rVT=400000\n\rADT=100\n\rG\n\r",60,1000);
			//HAL_UART_Transmit(&huart1,(uint8_t*)"m=1 y=3000\r",12,100);
			//HAL_UART_Transmit(&huart2,(uint8_t*)"m=1 y=3000\r",12,100);

			HAL_UART_Transmit(&huart1,(uint8_t*)"y=3000 m=1 ",12,100);
			HAL_UART_Transmit(&huart2,(uint8_t*)"y=3000 m=1 ",12,100);


			//HAL_UART_Transmit(&huart1,(uint8_t*)"m=1 y=1600\r\n",15,100);
			//HAL_UART_Transmit(&huart2,(uint8_t*)"m=1 y=1600\r\n",15,100);

			HAL_Delay(100);
		}
		else
		{
			//HAL_UART_Transmit(&huart1,(uint8_t*)"EIGN(W,0)\n\rZS\n\rX\n\r",20,1000);
			//HAL_UART_Transmit(&huart2,(uint8_t*)"EIGN(W,0)\n\rZS\n\rX\n\r",20,1000);

			//HAL_UART_Transmit(&huart1,(uint8_t*)"m=1 y=0\r",8,100);
			//HAL_UART_Transmit(&huart2,(uint8_t*)"m=1 y=0\r",8,100);


			HAL_UART_Transmit(&huart1,(uint8_t*)"y=0 m=1 ",8,100);
			HAL_UART_Transmit(&huart2,(uint8_t*)"y=0 m=1 ",8,100);

			HAL_Delay(100);
		}
 */
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	}
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  __HAL_RCC_SYSCFG_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Macro to configure the PLL clock source
  */
  __HAL_RCC_PLL_PLLSOURCE_CONFIG(RCC_PLLSOURCE_HSI);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48|RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 60;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV8;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV8;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_SPI3|RCC_PERIPHCLK_SPI1
                              |RCC_PERIPHCLK_CKPER;
  PeriphClkInitStruct.PLL3.PLL3M = 16;
  PeriphClkInitStruct.PLL3.PLL3N = 60;
  PeriphClkInitStruct.PLL3.PLL3P = 2;
  PeriphClkInitStruct.PLL3.PLL3Q = 2;
  PeriphClkInitStruct.PLL3.PLL3R = 3;
  PeriphClkInitStruct.PLL3.PLL3RGE = RCC_PLL3VCIRANGE_2;
  PeriphClkInitStruct.PLL3.PLL3VCOSEL = RCC_PLL3VCOMEDIUM;
  PeriphClkInitStruct.PLL3.PLL3FRACN = 0;
  PeriphClkInitStruct.CkperClockSelection = RCC_CLKPSOURCE_HSI;
  PeriphClkInitStruct.Spi123ClockSelection = RCC_SPI123CLKSOURCE_PLL3;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
{
	//static unsigned char cContADC1, cContADC2, cContADC3;
	static unsigned char cContADC3;

	/*if(hadc == &hadc1)
	{
		sADC1[cContADC1] = (short int)HAL_ADC_GetValue(hadc);
		if(++cContADC1>4)
			cContADC1 = 0;
	}
	else if(hadc == &hadc2)
	{
		sADC2[cContADC2] = (short int)HAL_ADC_GetValue(hadc);
		if(++cContADC2>3)
			cContADC2 = 0;
	}
	else*/ if(hadc == &hadc3)
	{
		sADC3[cContADC3] = (short int)HAL_ADC_GetValue(hadc);
		if(++cContADC3>4)
			cContADC3 = 0;
	}

}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef* huart)
{
	static unsigned char ucCount=0;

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
	else if (huart == &huart5)
	{
		HAL_UART_Receive_IT(&huart5, &ucRXBuff, 1);

		if(ucRXBuff == '*')
		{
			ucIHMReceivBuff[ucCount+1] = '\0';
			if(ucCount == 3)
				osThreadFlagsSet(ButtonsControllerTaskHandle, IHM_EVENT);//ucNewCommand = 1;
			ucCount=0;
		}
		else
		{
			ucIHMReceivBuff[ucCount] = ucRXBuff;
			ucCount++;
			if(ucCount>16)
				ucCount = 0;
		}
	}
}


/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6) {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */
	else if (htim->Instance == TIM7) {
		// Thread flag to start the task sensorsReading
		osThreadFlagsSet(SensorsReadingTaskHandle, SENSORS_READING_TIMER_INTERRUPT);
	}
  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
	/* User can add his own implementation to report the HAL error return state */

  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
	/* User can add his own implementation to report the file name and line number,
     tex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
