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
#include "adc.h"
#include "cordic.h"
#include "dma.h"
#include "fmac.h"
#include "i2c.h"
#include "iwdg.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "battery_service.h"
#include "ble_service.h"
#include "helmet_app.h"
#include "math_accel_service.h"
#include "radar_service.h"
#include "voice_service.h"
#include "ws2812_service.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/*
 * 主循环空闲睡眠开关。
 *
 * 0：关闭 __WFI()，保持原来的持续轮询方式。当前先默认关闭，用于排查“IMU无反应、
 *    串口不打印”的问题，确保主功能链路恢复。
 *
 * 1：主循环每轮任务处理完后进入普通 Sleep，等待中断唤醒。
 *
 * 注意：
 *   低功耗功能必须在 IMU、串口、雷达、语音、灯条全部稳定后再打开。
 *   如果打开后出现串口不打印或任务不运行，优先怀疑唤醒源/中断链路不完整。
 */
#define APP_ENABLE_IDLE_SLEEP        1U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
#if (APP_ENABLE_IDLE_SLEEP != 0U)
static void EnterIdleSleep(void);
#endif

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/*
 * 进入普通 Sleep 模式，等待下一次中断唤醒。
 *
 * 这里使用的是 Cortex-M 的 CPU Sleep，不是 Stop/Standby：
 *   - CPU 暂停执行，降低空闲功耗；
 *   - HCLK/PCLK、TIM、UART、DMA、I2C 等外设时钟仍保持运行；
 *   - 任意已使能中断都可以唤醒 CPU，例如 TIM6 10ms 节拍、SysTick、
 *     UART IDLE/DMA 中断、LSM6DSO EXTI 中断、WS2812 DMA 完成中断。
 *
 * 为什么不在这里 HAL_SuspendTick()：
 *   当前工程的雷达、灯条、语音、恢复逻辑仍使用 HAL_GetTick() 计时。
 *   如果暂停 SysTick，HAL_GetTick() 在睡眠期间不前进，会让保持时间、
 *   超时判断和状态机时间变得不准确。
 *
 */
#if (APP_ENABLE_IDLE_SLEEP != 0U)
static void EnterIdleSleep(void)
{
  SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;
  __DSB();
  __WFI();
  __ISB();
}
#endif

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
  MX_I2C1_Init();
  MX_USART2_UART_Init();
  MX_TIM6_Init();
  MX_USART1_UART_Init();
  MX_UART4_Init();
  MX_USART3_UART_Init();
  MX_TIM3_Init();
  MX_ADC1_Init();
  MX_TIM2_Init();
  MX_IWDG_Init();
  MX_CORDIC_Init();
  MX_FMAC_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_Base_Start_IT(&htim6);

  /*
   * 初始化 G474 数学加速服务。
   *
   * CORDIC：
   *   当前用于 IMU 姿态角 atan2(y, x) 的硬件相位计算。
   *
   * FMAC：
   *   当前先完成句柄接管和扩展预留，暂不替换现有轻量一阶滤波。
   */
  MathAccelService_Init(&hcordic, &hfmac);

  /*
   * HelmetApp 使用 USART2 作为电脑调试串口：
   *   PA2 -> USART2_TX
   *   PA3 -> USART2_RX
   *
   * 注意：F407 验证工程曾经用过 USART1；当前 G474 工程传入的是 &huart2。
  */
  HelmetApp_Init(&hi2c1, &huart2);

  /*
   * 雷达模块使用 USART1：
   *   PA9  -> USART1_TX，连接雷达 RX
   *   PA10 -> USART1_RX，连接雷达 TX
   * 当前正式硬件不再使用测试蜂鸣器，雷达结果由应用层触发语音和 WS2812 双闪。
   */
  RadarService_Init(&huart1);

  /*
   * 蓝牙模块使用 USART3：
   *   PB10 -> USART3_TX，连接 JDY-23 RX
   *   PB11 -> USART3_RX，连接 JDY-23 TX
   *
   * 上电后先把 JDY-23 配成从机、可广播、可连接、透明传输模式。
  */
  BleService_Init(&huart3, &huart2);
  VoiceService_Init(&huart4);

  /*
   * WS2812 左右灯条通道映射。
   *
   * Ws2812Service_Init() 的第 2 个参数表示“软件语义上的左灯”，
   * 第 3 个参数表示“软件语义上的右灯”。
   *
   * 当前 PCB/装配中两侧灯条实际安装方向与最初设计相反：
   *   - 软件想亮左灯时，需要驱动原先的右灯通道 TIM3_CH4；
   *   - 软件想亮右灯时，需要驱动原先的左灯通道 TIM3_CH3。
   *
   * 因此只在这里交换通道，helmet_app.c 中的左转/右转判断、语音左转/右转、
   * 雷达/跌倒双闪等上层逻辑都不需要再反向处理。
  */
  Ws2812Service_Init(&htim3, TIM_CHANNEL_4, TIM_CHANNEL_3);
  BatteryService_Init(&hadc1);

  /*
   * 启动 TIM2 作为 ADC1 regular conversion 的硬件触发源。
   *
   * CubeMX 当前配置：
   *   TIM2_TRGO = Update Event
   *   ADC1 regular external trigger = TIM2_TRGO rising edge
   *
   * BatteryService_Init() 已经启动 ADC DMA，TIM2 启动后会以 10Hz 产生 TRGO，
   * ADC 采样结果自动进入 DMA 循环缓冲区。语音查询电量时则走 injected ADC 主动采样。
   */
  (void)HAL_TIM_Base_Start(&htim2);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    HelmetApp_Task();
    RadarService_Task();
    BleService_Task();
    VoiceService_Task();
    Ws2812Service_Task();
    BatteryService_Task();

#if (APP_ENABLE_IDLE_SLEEP != 0U)
    /*
     * 所有轮询式服务都处理一轮后，让 CPU 进入 Sleep。
     * 下一次 TIM6/SysTick/UART/EXTI/DMA 中断会自动唤醒，
     * 然后继续从这里往下跑。
     */
    EnterIdleSleep();
#endif
    HAL_IWDG_Refresh(&hiwdg);
    //每次轮询完毕后喂狗，若中途卡住遍不会进行。定时达到后触发修复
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

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV2;
  RCC_OscInitStruct.PLL.PLLN = 28;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)
  {
    HelmetApp_OnTick10ms();
  }
}

void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
  Ws2812Service_OnPwmFinished(htim);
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
