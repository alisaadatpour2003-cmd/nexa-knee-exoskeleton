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
#include "adc.h"
#include "can.h"
#include "dma.h"
#include "tim.h"
#include "usb.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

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

int16_t ADC_DATA[8];
int16_t DATA[8];
uint8_t data[8];
int16_t counter;
int16_t counter2=0;

CAN_TxHeaderTypeDef txHeader;
uint32_t txMailBox;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

void Loop(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_CAN_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_TIM2_Init();
  MX_USB_PCD_Init();
  /* USER CODE BEGIN 2 */


	txHeader.DLC=7;
	txHeader.ExtId=0;


	txHeader.RTR=CAN_RTR_DATA;
	txHeader.IDE=CAN_ID_STD;


	HAL_CAN_Start(&hcan);

	TIM1->PSC = 63;
	TIM1->ARR = 1000;
	HAL_TIM_Base_Start_IT(&htim1);

	TIM2->PSC = 63;
	TIM2->ARR = 3256;	//307hz L
	//TIM2->ARR = 2724;	//367hz R
	HAL_TIM_Base_Start_IT(&htim2);


	HAL_ADC_Start_DMA(&hadc1,(uint32_t *)ADC_DATA,6);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL16;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC|RCC_PERIPHCLK_USB;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV8;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

void Loop(void)
{

     DATA[0]= ADC_DATA[0] ;   //M3
     DATA[1]= ADC_DATA[1] ;		//M5
     DATA[2]= ADC_DATA[2] ;			//H
     DATA[3]= ADC_DATA[3] ;	  //MF
     DATA[4]= ADC_DATA[4] ;  			 	//M1
     DATA[5]= ADC_DATA[5] ;    //BT


//x=[0 34 32.65 15 -13 -7.5];
//y=[0 81 127.75 168.5 163 210];
//force=[H MF M5 M3 M5 BT];
//copx=sum(x.*f)/sum(force);
//copy=sum(y.*f)/sum(force);

}

void loop_can(void)
{

	counter++;

		if(counter2 < 5)
		{
					txHeader.StdId=280; //PULS
			    data[0] = 'C';
					HAL_CAN_AddTxMessage(&hcan,&txHeader,data,&txMailBox);
			counter2++;
		}


	if(counter == 3)
	{
		counter=1;
	}


			txHeader.StdId=285; //L
			//txHeader.StdId=286;  //R


	if(counter == 1)
	{
		data[0] = 'A';
		data[1] = (DATA[0] & 0xff);
		data[2] = (DATA[0] & 0xff00) >> 8;
		data[3] = (DATA[1] & 0xff);
		data[4] = (DATA[1] & 0xff00) >> 8;
		data[5] = (DATA[2] & 0xff);
		data[6] = (DATA[2] & 0xff00) >> 8;
	}

	else if(counter == 2)
	{
		data[0] = 'B';
		data[1] = (DATA[3] & 0xff);
		data[2] = (DATA[3] & 0xff00) >> 8;
		data[3] = (DATA[4] & 0xff);
		data[4] = (DATA[4] & 0xff00) >> 8;
		data[5] = (DATA[5] & 0xff);
		data[6] = (DATA[5] & 0xff00) >> 8;
	}
	HAL_CAN_AddTxMessage(&hcan,&txHeader,data,&txMailBox);
	}



/* USER CODE END 4 */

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

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
