/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "can.h"
#include "dma.h"
#include "usart.h"
#include "gpio.h"
#include "proto.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdio.h"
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
CAN_RxHeaderTypeDef rxHeader;
uint8_t rxCanData[8];

uint8_t rxPacket[PROTO_HEADER_LEN + PROTO_MAX_DATA_LEN + PROTO_TAIL_LEN];
uint8_t rxData[PROTO_MAX_DATA_LEN];
uint16_t rxIndex = 0U;
uint16_t rxNeed = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

//加一个 CAN 过滤器初始化函数，全放行模式
static void CAN_Filter_Init_AllPass(void)
{
  CAN_FilterTypeDef filter = {0};

  filter.FilterBank = 0;
  filter.FilterMode = CAN_FILTERMODE_IDMASK;
  filter.FilterScale = CAN_FILTERSCALE_32BIT;
  filter.FilterIdHigh = 0x0000;
  filter.FilterIdLow = 0x0000;
  filter.FilterMaskIdHigh = 0x0000;
  filter.FilterMaskIdLow = 0x0000;
  filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
  filter.FilterActivation = ENABLE;

  HAL_CAN_ConfigFilter(&hcan, &filter);
}

static void uart_send_bytes(const uint8_t *buf, uint16_t len)
{
  HAL_UART_Transmit(&huart1, (uint8_t *)buf, len, HAL_MAX_DELAY);
}

static void uart_send_len_seq(uint16_t data_len, uint8_t seq)
{
  char head[40];
  int n = snprintf(head, sizeof(head), "LEN:%u SEQ:%u ", (unsigned)data_len, (unsigned)seq);
  if (n > 0)
  {
    uart_send_bytes((const uint8_t *)head, (uint16_t)n);
  }
}
// 与proto.c一致的CRC16算法，用于仅做状态打印
static uint16_t crc16_calc_local(const uint8_t *p, uint16_t len)
{
  uint16_t crc = 0xFFFF;
  for (uint16_t i = 0; i < len; i++)
  {
    crc ^= ((uint16_t)p[i] << 8);
    for (uint8_t j = 0; j < 8; j++)
    {
      if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
      else              crc = (crc << 1);
    }
  }
  return crc;
}

static void uart_send_crc_result(uint8_t crc8_ok, uint8_t crc16_ok)
{
  static const uint8_t s1[] = " CRC8:OK CRC16:OK\r\n";
  static const uint8_t s2[] = " CRC8:OK CRC16:FAIL\r\n";
  static const uint8_t s3[] = " CRC8:FAIL CRC16:OK\r\n";
  static const uint8_t s4[] = " CRC8:FAIL CRC16:FAIL\r\n";

  if (crc8_ok && crc16_ok) uart_send_bytes(s1, (uint16_t)(sizeof(s1) - 1U));
  else if (crc8_ok)        uart_send_bytes(s2, (uint16_t)(sizeof(s2) - 1U));
  else if (crc16_ok)       uart_send_bytes(s3, (uint16_t)(sizeof(s3) - 1U));
  else                     uart_send_bytes(s4, (uint16_t)(sizeof(s4) - 1U));
}

static void can_recv_stream_feed(const uint8_t *buf, uint8_t len)
{
  for (uint8_t i = 0U; i < len; i++)
  {
    uint8_t b = buf[i];

    if (rxIndex == 0U)
    {
      if (b != PROTO_SOF) continue;
      rxPacket[rxIndex++] = b;
      continue;
    }

    if (rxIndex >= (uint16_t)sizeof(rxPacket))
    {
      rxIndex = 0U;
      rxNeed = 0U;
      continue;
    }

    rxPacket[rxIndex++] = b;

    if (rxIndex == PROTO_HEADER_LEN)
    {
      uint16_t data_len = (uint16_t)rxPacket[1] | ((uint16_t)rxPacket[2] << 8);
      if (data_len > PROTO_MAX_DATA_LEN)
      {
        rxIndex = 0U;
        rxNeed = 0U;
        continue;
      }
      rxNeed = (uint16_t)(PROTO_HEADER_LEN + data_len + PROTO_TAIL_LEN);
    }

    if ((rxNeed > 0U) && (rxIndex == rxNeed))
    {
      uint16_t data_len = (uint16_t)rxPacket[1] | ((uint16_t)rxPacket[2] << 8);
      uint8_t seq = rxPacket[3];

      uint8_t crc8_ok;
      uint8_t crc16_ok;

      uint8_t crc8_calc = proto_crc8(rxPacket, 4U);
      uint16_t crc16_calc = crc16_calc_local(rxPacket, (uint16_t)(PROTO_HEADER_LEN + data_len));
      uint16_t crc16_recv = (uint16_t)rxPacket[PROTO_HEADER_LEN + data_len]
                          | ((uint16_t)rxPacket[PROTO_HEADER_LEN + data_len + 1U] << 8);

      crc8_ok = (crc8_calc == rxPacket[4]) ? 1U : 0U;
      crc16_ok = (crc16_calc == crc16_recv) ? 1U : 0U;

      uart_send_len_seq(data_len, seq);                    // 新增：前置打印 length+seq
      uart_send_bytes(&rxPacket[PROTO_HEADER_LEN], data_len);
      uart_send_crc_result(crc8_ok, crc16_ok);

      rxIndex = 0U;
      rxNeed = 0U;
    }
  }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan_ptr)
{
  
  HAL_CAN_GetRxMessage(hcan_ptr, CAN_RX_FIFO0, &rxHeader, rxCanData);
  can_recv_stream_feed(rxCanData, rxHeader.DLC);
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

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_CAN_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  CAN_Filter_Init_AllPass();
  HAL_CAN_Start(&hcan);
  HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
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
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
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
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */


