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
#include "dma.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "ld2451.h"
#include "uart_debug.h"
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
LD2451_RadarData_t g_radar_data;
uint32_t frame_count = 0;
uint32_t error_count = 0;
uint32_t last_status_time = 0;

/* 报警相关变量 */
#define ALARM_DISTANCE_THRESHOLD  5   // 报警距离阈值（米）

static uint8_t alarm_active = 0;      // 报警激活标志
static uint32_t last_blink_time = 0;  // 上次闪烁时间
static uint8_t led_state = 0;         // LED状态
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* printf 重定向到 UART2（与 UART_Debug_Printf 共存） */
int fputc(int ch, FILE *f)
{
    HAL_UART_Transmit(&huart2, (uint8_t*)&ch, 1, 10);
    return ch;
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
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  /* 初始化调试串口 */
  UART_Debug_Init();
  UART_Debug_SendString("\r\n");
  UART_Debug_SendString("========================================\r\n");
  UART_Debug_SendString("       LD2451 Radar Test Started\r\n");
  UART_Debug_SendString("========================================\r\n");
  UART_Debug_SendString("\r\n");

  /* 初始化LD2451（UART1 DMA接收） */
  LD2451_Init(&huart1);
  HAL_Delay(100);

  /* 初始化报警GPIO */
  HAL_GPIO_WritePin(led_GPIO_Port, led_Pin, GPIO_PIN_RESET);      // LED初始低电平（灭）
  HAL_GPIO_WritePin(beer_GPIO_Port, beer_Pin, GPIO_PIN_SET);  // 蜂鸣器初始高电平（不响）

  /* 可选：配置雷达参数（如果不配置，雷达使用上次保存的参数） */
  UART_Debug_SendString("Configuring radar...\r\n");
  LD2451_ConfigRadar();
  UART_Debug_SendString("Radar config done.\r\n");
  UART_Debug_SendString("\r\n");

    
    /* ========== 4. 等待雷达开始上报 ========== */
    HAL_Delay(200);
    UART_Debug_Separator("Receiving Data");
    UART_Debug_Printf("[INFO] Waiting for radar data...\r\n");
    UART_Debug_Printf("------------------------------------------------------------\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
		   //获取解析后的雷达数据 
        if (LD2451_GetRadarData(&g_radar_data))
        {
            frame_count++;
            UART_Debug_Printf("Targets: %d, Alarm: 0x%02X\r\n",
                        g_radar_data.target_num, g_radar_data.alarm);

      for (int i = 0; i < g_radar_data.target_num && i < 10; i++)
      {
        UART_Debug_Printf("  [%d] Angle=%d°, Dist=%dm, Dir=%s, Speed=%dkm/h, SNR=%d\r\n",
                          i,
                          g_radar_data.targets[i].angle,
                          g_radar_data.targets[i].distance,
                          g_radar_data.targets[i].speed_dir ? "靠近" : "远离",
                          g_radar_data.targets[i].speed,
                          g_radar_data.targets[i].snr);

        /* 检查是否需要报警：距离小于5m且正在靠近 */
        if (g_radar_data.targets[i].distance <= ALARM_DISTANCE_THRESHOLD &&
            g_radar_data.targets[i].speed_dir == 0x01)  // 靠近
        {
          alarm_active = 1;
          break;  // 只要有一个目标满足条件就报警
        }
      }
      UART_Debug_NewLine();
            //打印帧信息 
            /*if (g_radar_data.target_num > 0)
            {
                UART_Debug_Printf("[%04lu] Targets=%d, Alarm=%s ",
                                  frame_count,
                                  g_radar_data.target_num,
                                  (g_radar_data.alarm == 0x01) ? "NEAR" : "NONE");
                
                for (int i = 0; i < g_radar_data.target_num && i < 10; i++)
                {
                    UART_Debug_Printf("| T%d: %3d° %3dm %3dkm/h SNR%d ",
                                      i + 1,
                                      g_radar_data.targets[i].angle,
                                      g_radar_data.targets[i].distance,
                                      g_radar_data.targets[i].speed,
                                      g_radar_data.targets[i].snr);
                }
                UART_Debug_Printf("\r\n");
            }
            else
            {
                UART_Debug_Printf("[%04lu] No targets, Alarm=%s\r\n",
                                  frame_count,
                                  (g_radar_data.alarm == 0x01) ? "NEAR" : "NONE");
            }
        */
        
         //每10秒打印一次状态 
				 }
        if (HAL_GetTick() - last_status_time > 1000)
        {
            last_status_time = HAL_GetTick();
            UART_Debug_Printf("[STATUS] Running... Frames: %lu, Errors: %lu\r\n",
                              frame_count, error_count);
        }

        /* 报警处理：LED闪烁和蜂鸣器 */
        if (alarm_active)
        {
          /* LED快速闪烁（约100ms间隔） */
          if (HAL_GetTick() - last_blink_time > 100)
          {
            last_blink_time = HAL_GetTick();
            led_state = !led_state;
            HAL_GPIO_WritePin(led_GPIO_Port, led_Pin, led_state ? GPIO_PIN_SET : GPIO_PIN_RESET);
            /* 蜂鸣器随LED同步响（低电平触发） */
            HAL_GPIO_WritePin(beer_GPIO_Port, beer_Pin, led_state ? GPIO_PIN_RESET : GPIO_PIN_SET);
          }
        }
        else
        {
          /* 无报警时关闭LED和蜂鸣器 */
          HAL_GPIO_WritePin(led_GPIO_Port, led_Pin, GPIO_PIN_RESET);      // LED灭
          HAL_GPIO_WritePin(beer_GPIO_Port, beer_Pin, GPIO_PIN_SET);  // 蜂鸣器不响
          led_state = 0;
        }

        /* 每次循环重置报警标志，下一帧重新判断 */
        alarm_active = 0;

        HAL_Delay(10);  // 缩短延时以提高响应速度
			}
    
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		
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
