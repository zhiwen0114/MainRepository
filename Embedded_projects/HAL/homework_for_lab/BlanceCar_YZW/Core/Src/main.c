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
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "encoder.h"
#include "motor.h"
#include "mpu6050.h"
#include "PID.h"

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


MPU6050_t MPU6050;
volatile uint8_t pid_tick = 0;
int move_cmd = 0;
int turn_cmd = 0;

int16_t Encoder_left;
int16_t Encoder_right;
float APRS_left ;
float APRS_right;
volatile char buffer[256] = {0};
volatile uint32_t len;
uint8_t cnt=0;

/*
 * Yaw 表示绕竖直 Z 轴的偏航角，单位为度（deg）。
 * MPU6050 在 +-250 deg/s 量程下的灵敏度为 131 LSB/(deg/s)，
 * 因此将原始值 Gyro_Z_RAW 除以 131 后对时间积分即可得到相对 Yaw。
 * 该角度上电时从 0 度开始，未使用磁力计校正，静止时也会因零偏缓慢漂移。
 */
float yaw_angle_deg = 0.0f;
uint32_t yaw_last_tick_ms = 0;
uint32_t yaw_last_tx_ms = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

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
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_I2C2_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
  while (MPU6050_Init(&hi2c2) == 1);
  HAL_TIM_Base_Start_IT(&htim1);

  HAL_TIM_PWM_Start(&htim2,TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim2,TIM_CHANNEL_2);
  HAL_TIM_Encoder_Start(&htim3,TIM_CHANNEL_1);
  HAL_TIM_Encoder_Start(&htim3,TIM_CHANNEL_2);
  HAL_TIM_Encoder_Start(&htim4,TIM_CHANNEL_1);
  HAL_TIM_Encoder_Start(&htim4,TIM_CHANNEL_2);

  Set_pwm(0,0);

  /* 记录积分起始时刻，避免第一次计算使用从系统上电开始累计的时间。 */
  yaw_last_tick_ms = HAL_GetTick();
  yaw_last_tx_ms = yaw_last_tick_ms;


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // Encoder_left = Read_Encoder(3);
    // Encoder_right = Read_Encoder(4);

    // uint16_t len = sprintf(buffer, "L:%d R:%d\r\n", Encoder_left, Encoder_right);
    // //sprintf的返回值是size（byte）
    // HAL_UART_Transmit(&huart2,buffer,len,HAL_MAX_DELAY);

    // MPU6050_Read_All(&hi2c2, &MPU6050);
    // len =sprintf(buffer,"加速度 x:%.2f \t y:%.2f \t z:%.2f\n",MPU6050.Ax,MPU6050.Ay,MPU6050.Az);
    // HAL_UART_Transmit(&huart2,buffer,len,HAL_MAX_DELAY);
    // len =sprintf(buffer,"陀螺仪 x:%.2f \t y:%.2f \t z:%.2f\n",MPU6050.Gx,MPU6050.Gy,MPU6050.Gz);
    // HAL_UART_Transmit(&huart2,buffer,len,HAL_MAX_DELAY);
    // len =sprintf(buffer,"温度 %.2f\n",MPU6050.Temperature);
    // HAL_UART_Transmit(&huart2,buffer,len,HAL_MAX_DELAY);

    // len =sprintf(buffer,"X: %f, Y: %f\n\n", MPU6050.KalmanAngleX, MPU6050.KalmanAngleY);
    // HAL_UART_Transmit(&huart2,buffer,len,HAL_MAX_DELAY);

    if (pid_tick){
    pid_tick = 0;
    MPU6050_Read_All(&hi2c2, &MPU6050);

    // /*
    //  * 使用原始 Z 轴陀螺仪数据计算相对 Yaw：
    //  *   角速度(deg/s) = 原始值(LSB) / 131
    //  *   角度(deg) += 角速度(deg/s) * 采样间隔(s)
    //  * tick 是 HAL 毫秒计时值的常用简称，两个无符号 tick 相减也能处理计时器回绕。
    //  */
    // uint32_t yaw_now_ms = HAL_GetTick();
    // float yaw_dt_s = (float)(yaw_now_ms - yaw_last_tick_ms) / 1000.0f;
    // yaw_last_tick_ms = yaw_now_ms;
    // yaw_angle_deg += ((float)MPU6050.Gyro_Z_RAW / 131.0f) * yaw_dt_s;
    //
    // /* 将显示范围约束到 [-180, 180] 度，便于蓝牙串口终端观察。 */
    // if (yaw_angle_deg > 180.0f) yaw_angle_deg -= 360.0f;
    // if (yaw_angle_deg < -180.0f) yaw_angle_deg += 360.0f;
    //
    // /*
    //  * TXD/RXD 对应 USART2。每 50 ms（20 Hz）发送一次，避免 9600 波特率
    //  * 占用过多控制时间；IT 是 Interrupt（中断）的缩写，发送过程不会阻塞平衡环。
    //  */
    // if ((yaw_now_ms - yaw_last_tx_ms) >= 50U &&
    //     HAL_UART_GetState(&huart2) == HAL_UART_STATE_READY) {
    //   yaw_last_tx_ms = yaw_now_ms;
    //   len = (uint32_t)snprintf((char *)buffer, sizeof(buffer),
    //                            "YAW:%.2f\r\n", yaw_angle_deg);
    //   HAL_UART_Transmit_IT(&huart2, (uint8_t *)buffer, (uint16_t)len);
    // }

    Control(&MPU6050, move_cmd, turn_cmd);
    }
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
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1) {
      pid_tick = 1;
      //  cnt++;
      //  if (cnt==1) {
      //    cnt =0;
      //     MPU6050_Read_All(&hi2c2, &MPU6050);
      //     len =sprintf(buffer,"%f, %f, %d, %f\n",MPU6050.Ay,MPU6050.Ay_f1_Angle,
      //                                                MPU6050.Gyro_Y_RAW,MPU6050.Gy_f2);
      //     HAL_UART_Transmit(&huart2,(uint8_t*)buffer,len,HAL_MAX_DELAY);
      //
      // }
    }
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
