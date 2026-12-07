/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */


// hse ro faal kardam, va clock configuration ham taghir dadam
// to adc sample time rank 7 , 8 chera ba baqie fargh dare?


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
#include <stdbool.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum _MotorType {
  MOTOR_TYPE_T_MOTOR,
  MOTOR_TYPE_SMC,
  MOTOR_TYPE_UNDEFINED,
} MotorType;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE BEGIN PD */
#define CONFIG_FSR_RIGHT

#ifdef CONFIG_FSR_LEFT
  #define CONFIG_FSR_CAN_ID_1       0x302
  #define CONFIG_FSR_CAN_ID_2       0x303
  #define CONFIG_T_MOTOR_ID         0x2
#endif

#ifdef CONFIG_FSR_RIGHT
  #define CONFIG_FSR_CAN_ID_1       0x300   // id haro check kon nemidonam 2ta bashe ya na
  #define CONFIG_FSR_CAN_ID_2       0x301
  #define CONFIG_T_MOTOR_ID         0x0
#endif

#define CONFIG_SMC_ID               0x280
#define T_MOTOR_COMMAND_SIGNATURE   0x3
/* USER CODE END PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
volatile uint16_t adc_raw_data[8];
volatile uint16_t fsr_data[8];

CAN_TxHeaderTypeDef TxHeader1;
CAN_TxHeaderTypeDef TxHeader2;
uint8_t TxData1[8];
uint8_t TxData2[8];
uint32_t TxMailbox;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
MotorType get_motor_type_by_id(int can_id)
{
  if (can_id == CONFIG_T_MOTOR_ID)  return MOTOR_TYPE_T_MOTOR;
  else if (can_id == CONFIG_SMC_ID) return MOTOR_TYPE_SMC;

  return MOTOR_TYPE_UNDEFINED;
}

bool check_t_motor_command(uint8_t* data)
{
  return data[0] == T_MOTOR_COMMAND_SIGNATURE;
}

bool should_respond(MotorType motor_type, uint8_t* rx_data)
{
  return motor_type == MOTOR_TYPE_SMC || (motor_type == MOTOR_TYPE_T_MOTOR && check_t_motor_command(rx_data));
}

static void pack_fsr_data(const volatile uint16_t* src, uint8_t* dst)
{
  for (int i = 0; i < 4; i++)
  {
    dst[2 * i]     = (uint8_t)(src[i] & 0xFF);
    dst[2 * i + 1] = (uint8_t)((src[i] >> 8) & 0xFF);
  }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef* hcan_ptr)
{
  CAN_RxHeaderTypeDef rx_header;
  uint8_t rx_data[8];

  while (HAL_CAN_GetRxFifoFillLevel(hcan_ptr, CAN_RX_FIFO0) > 0)
  {
    if (HAL_CAN_GetRxMessage(hcan_ptr, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK)  continue;
    if (!should_respond(get_motor_type_by_id(rx_header.StdId), rx_data))  continue;

    pack_fsr_data(&fsr_data[0], TxData1);
    pack_fsr_data(&fsr_data[4], TxData2);

    HAL_CAN_AddTxMessage(hcan_ptr, &TxHeader1, TxData1, &TxMailbox);
    HAL_CAN_AddTxMessage(hcan_ptr, &TxHeader2, TxData2, &TxMailbox);
    // baraye debug
    // if (HAL_CAN_AddTxMessage(hcan_ptr, &TxHeader1, TxData1, &TxMailbox) != HAL_OK) {...}
    // if (HAL_CAN_AddTxMessage(hcan_ptr, &TxHeader2, TxData2, &TxMailbox) != HAL_OK) {...}
  }
}

// void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef* hcan_ptr)
// {
//   CAN_RxHeaderTypeDef rx_header;
//   uint8_t rx_data[8];

//   while (HAL_CAN_GetRxFifoFillLevel(hcan_ptr, CAN_RX_FIFO0) > 0)
//   {
//     if (HAL_CAN_GetRxMessage(hcan_ptr, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK)  continue;
//     if (!should_respond(get_motor_type_by_id(rx_header.StdId), rx_data))  continue;

//     TxData1[0] = (uint8_t)(fsr_data[0] & 0xFF);
//     TxData1[1] = (uint8_t)((fsr_data[0] >> 8) & 0xFF);
//     TxData1[2] = (uint8_t)(fsr_data[1] & 0xFF);
//     TxData1[3] = (uint8_t)((fsr_data[1] >> 8) & 0xFF);
//     TxData1[4] = (uint8_t)(fsr_data[2] & 0xFF);
//     TxData1[5] = (uint8_t)((fsr_data[2] >> 8) & 0xFF);
//     TxData1[6] = (uint8_t)(fsr_data[3] & 0xFF);
//     TxData1[7] = (uint8_t)((fsr_data[3] >> 8) & 0xFF);

//     TxData2[0] = (uint8_t)(fsr_data[4] & 0xFF);
//     TxData2[1] = (uint8_t)((fsr_data[4] >> 8) & 0xFF);
//     TxData2[2] = (uint8_t)(fsr_data[5] & 0xFF);
//     TxData2[3] = (uint8_t)((fsr_data[5] >> 8) & 0xFF);
//     TxData2[4] = (uint8_t)(fsr_data[6] & 0xFF);
//     TxData2[5] = (uint8_t)((fsr_data[6] >> 8) & 0xFF);
//     TxData2[6] = (uint8_t)(fsr_data[7] & 0xFF);
//     TxData2[7] = (uint8_t)((fsr_data[7] >> 8) & 0xFF);

//     HAL_CAN_AddTxMessage(hcan_ptr, &TxHeader1, TxData1, &TxMailbox);
//     HAL_CAN_AddTxMessage(hcan_ptr, &TxHeader2, TxData2, &TxMailbox);
//   }
// }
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
  // MX_TIM1_Init();
  // MX_TIM3_Init();
  // MX_TIM2_Init();
  // MX_USB_PCD_Init();
  /* USER CODE BEGIN 2 */
  TxHeader1.StdId = CONFIG_FSR_CAN_ID_1;
  TxHeader1.IDE = CAN_ID_STD;
  TxHeader1.RTR = CAN_RTR_DATA;
  TxHeader1.DLC = 8;

  TxHeader2.StdId = CONFIG_FSR_CAN_ID_2;
  TxHeader2.IDE = CAN_ID_STD;
  TxHeader2.RTR = CAN_RTR_DATA;
  TxHeader2.DLC = 8;


  CAN_FilterTypeDef can_filter;
  can_filter.FilterBank = 0;
  can_filter.FilterMode = CAN_FILTERMODE_IDMASK;
  can_filter.FilterScale = CAN_FILTERSCALE_32BIT;
  can_filter.FilterIdHigh = CONFIG_SMC_ID << 5;
  can_filter.FilterIdLow = 0;
  can_filter.FilterMaskIdHigh = 0x7FF << 5;
  can_filter.FilterMaskIdLow = 0;
  can_filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  can_filter.FilterActivation = ENABLE;
  HAL_CAN_ConfigFilter(&hcan, &can_filter);    // ina ro ba error_handler bezaram ya na?

  can_filter.FilterBank = 1;
  can_filter.FilterMode = CAN_FILTERMODE_IDMASK;
  can_filter.FilterScale = CAN_FILTERSCALE_32BIT;
  can_filter.FilterIdHigh = CONFIG_T_MOTOR_ID << 5;
  can_filter.FilterIdLow = 0;
  can_filter.FilterMaskIdHigh = 0x7FF << 5;
  can_filter.FilterMaskIdLow = 0;
  can_filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  can_filter.FilterActivation = ENABLE;
  HAL_CAN_ConfigFilter(&hcan, &can_filter);

  HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
  HAL_CAN_Start(&hcan);

  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_raw_data, 8);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    for (int i = 0; i < 8; i++)
    {
      fsr_data[i] = adc_raw_data[i];
    }

    HAL_Delay(1);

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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL_DIV1_5;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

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
