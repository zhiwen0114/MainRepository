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
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "oled.h"      // OLED驱动
#include "font.h"      // 字体库
#include "complementary.h" //一阶互补滤波
#include "mpu6050.h"   // MPU6050驱动
#include <stdio.h>     // sprintf格式化
#include <math.h>      // M_PI等数学常量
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

// 选择字体（16x8像素ASCII字体，清晰且占用空间适中）
const ASCIIFont *myFont = &afont16x8;
// 定义互补滤波器
ComplementaryFilter compFilter;
// 陀螺仪零偏（单位：°/s），通过上电校准获得
float gyro_bias[3] = {0.0f, 0.0f, 0.0f};
// 数据就绪标志（由定时器中断每10ms置1）
volatile uint8_t data_ready = 0;
// 显示模式标志（0: 原始数据, 1: 姿态角）
volatile uint8_t display_mode = 1;
// 用于存放原始数据（单位：g 和 °/s）及欧拉角
float ax, ay, az;           // 加速度 (g)
float gx_dps, gy_dps, gz_dps; // 陀螺仪 (°/s)，用于显示
float pitch, roll, yaw;     // 姿态角 (°)
// 注意：用于姿态解算的陀螺仪值需转换为 rad/s，将在读取后计算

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
  MX_I2C1_Init();
  MX_TIM2_Init();
  MX_I2C2_Init();
  /* USER CODE BEGIN 2 */
  // 等待OLED上电稳定（建议至少20ms）
  HAL_Delay(20);

  // 初始化OLED（使用I2C1）
  OLED_Init();

  // 在初始化 OLED 之后，MPU6050_Init 之前添加：
  OLED_NewFrame();
  OLED_PrintASCIIString(0, 0, "Scanning I2C2...", myFont, OLED_COLOR_NORMAL);
  OLED_ShowFrame();
  HAL_Delay(500);

  OLED_NewFrame();
  OLED_PrintASCIIString(0, 0, "MPU6050 Init...", myFont, OLED_COLOR_NORMAL);
  OLED_ShowFrame();

  uint8_t initStatus = MPU6050_Init(&hi2c2, AFS_2G, GFS_250DPS);
  if (initStatus != 0) {
    OLED_NewFrame();
    if (initStatus == 1) {
      OLED_PrintASCIIString(0, 0, "No Device!", myFont, OLED_COLOR_NORMAL);
    } else if (initStatus == 2) {
      OLED_PrintASCIIString(0, 0, "WHO_AM_I Err", myFont, OLED_COLOR_NORMAL);
    } else {
      OLED_PrintASCIIString(0, 0, "Init Failed", myFont, OLED_COLOR_NORMAL);
    }
    OLED_ShowFrame();
    while(1);
  }
  // 初始化MPU6050（使用I2C2）
  // 参数：加速度量程±2g，陀螺仪量程±250°/s

  Complementary_Init(&compFilter, 0.2f, 0.01f); // alpha=0.2, dt=0.01s
  Complementary_SetStaticDetection(&compFilter, 1, 0.99f); // 启用，静止时陀螺仪信任系数0.99

  // ----- 陀螺仪零偏校准（上电静止校准）-----
  // 采集100次静止时的陀螺仪数据，求平均值作为零偏（单位：LSB）
  HAL_Delay(1000);
  //等待静止一秒再校准零偏
  //  **raw原始的，sum总和，规范化变量名表示也要学习**
  int16_t gx_raw, gy_raw, gz_raw, temp_raw;
  float sum_gx = 0.0f, sum_gy = 0.0f, sum_gz = 0.0f;
  //数据用单精度浮点数就行

  for (int i = 0; i < 200; i++) {
    // 从MPU6050读取原始数据（忽略加速度和温度，只读陀螺仪）
    int16_t  a[8];//虚拟指针
    MPU6050_Read_All(&hi2c2, a, a, a, &gx_raw, &gy_raw, &gz_raw, &temp_raw);

    sum_gx += gx_raw;
    sum_gy += gy_raw;
    sum_gz += gz_raw;
    HAL_Delay(10);   // 每10ms采集一次，共约2秒
  }

  // 将LSB平均值转换为°/s（量程±250°/s时，灵敏度131 LSB/(°/s)
  //陀螺仪传感器输出的原始值是 “数字量（LSB）”，而非直接的物理单位。
  // sum_gx/gy/gz：是陀螺仪x/y/z轴采集的100次原始LSB数据的累加和
  // 除以100是求平均，加.0f确保浮点运算
  // 第二步：÷ 131.0f → 按灵敏度将LSB平均值转换为°/s单位
  gyro_bias[0] = (sum_gx / 200.0f) / 131.0f;
  gyro_bias[1] = (sum_gy / 200.0f) / 131.0f;
  gyro_bias[2] = (sum_gz / 200.0f) / 131.0f;

  uint32_t start_tick = HAL_GetTick();
  while (HAL_GetTick() - start_tick < 5000)   // 持续5秒
  {

    int16_t ax_raw, ay_raw, az_raw, gx_raw, gy_raw, gz_raw, temp_raw;
    if (MPU6050_Read_All(&hi2c2, &ax_raw, &ay_raw, &az_raw,
                         &gx_raw, &gy_raw, &gz_raw, &temp_raw) == HAL_OK)
      //把未处理的数据转换为dps单位的数据
    {
      float ax, ay, az, gx_dps, gy_dps, gz_dps;
      MPU6050_Convert_Accel(ax_raw, &ax, AFS_2G);
      MPU6050_Convert_Accel(ay_raw, &ay, AFS_2G);
      MPU6050_Convert_Accel(az_raw, &az, AFS_2G);
      MPU6050_Convert_Gyro(gx_raw, &gx_dps, GFS_250DPS);
      MPU6050_Convert_Gyro(gy_raw, &gy_dps, GFS_250DPS);
      MPU6050_Convert_Gyro(gz_raw, &gz_dps, GFS_250DPS);

      // 减去零偏（使显示值更接近真实角速度）
      gx_dps -= gyro_bias[0];
      gy_dps -= gyro_bias[1];
      gz_dps -= gyro_bias[2];

      // 刷新OLED显示
      OLED_NewFrame();
      char line[32];

      // 加速度（左侧）
      sprintf(line, "AX:%.1f", ax);
      OLED_PrintASCIIString(0, 0, line, myFont, OLED_COLOR_NORMAL);
      sprintf(line, "AY:%.1f", ay);
      OLED_PrintASCIIString(0, 16, line, myFont, OLED_COLOR_NORMAL);
      sprintf(line, "AZ:%.1f", az);
      OLED_PrintASCIIString(0, 32, line, myFont, OLED_COLOR_NORMAL);

      // 陀螺仪（右侧，从x=64开始）
      sprintf(line, "GX:%.1f", gx_dps);
      OLED_PrintASCIIString(64, 0, line, myFont, OLED_COLOR_NORMAL);
      sprintf(line, "GY:%.1f", gy_dps);
      OLED_PrintASCIIString(64, 16, line, myFont, OLED_COLOR_NORMAL);
      sprintf(line, "GZ:%.1f", gz_dps);
      OLED_PrintASCIIString(64, 32, line, myFont, OLED_COLOR_NORMAL);

      OLED_ShowFrame();
    }
    HAL_Delay(100);   // 10Hz 更新率
  }

  // 启动定时器2中断（每10ms触发一次）
  // 注意：定时器配置已在MX_TIM2_Init中完成，此处只需启动中断
  HAL_TIM_Base_Start_IT(&htim2);
  // 记录上次处理时间戳（ms），用于计算真实的采样间隔dt
  uint32_t last_update_tick = HAL_GetTick();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // 检查数据就绪标志（由定时器中断每10ms置1）
    if (data_ready) {
      data_ready = 0;

        // 计算真实采样周期（秒），并更新互补滤波器的dt
        uint32_t now_tick = HAL_GetTick();
        float real_dt = (now_tick > last_update_tick) ? ((now_tick - last_update_tick) / 1000.0f) : compFilter.dt;
        if (real_dt <= 0.0f) real_dt = compFilter.dt;
        compFilter.dt = real_dt;
        last_update_tick = now_tick;

      int16_t ax_raw, ay_raw, az_raw, gx_raw, gy_raw, gz_raw, temp_raw;
      if (MPU6050_Read_All(&hi2c2, &ax_raw, &ay_raw, &az_raw,
                            &gx_raw, &gy_raw, &gz_raw, &temp_raw) == HAL_OK)
        {
        float ax, ay, az, gx_dps, gy_dps, gz_dps;
        MPU6050_Convert_Accel(ax_raw, &ax, AFS_2G);
        MPU6050_Convert_Accel(ay_raw, &ay, AFS_2G);
        MPU6050_Convert_Accel(az_raw, &az, AFS_2G);
        MPU6050_Convert_Gyro(gx_raw, &gx_dps, GFS_250DPS);
        MPU6050_Convert_Gyro(gy_raw, &gy_dps, GFS_250DPS);
        MPU6050_Convert_Gyro(gz_raw, &gz_dps, GFS_250DPS);

        // 减去零偏（单位：°/s）
        gx_dps -= gyro_bias[0];
        gy_dps -= gyro_bias[1];
        gz_dps -= gyro_bias[2];

        // 转 rad/s
        float gx_rad = gx_dps * (M_PI / 180.0f);
        float gy_rad = gy_dps * (M_PI / 180.0f);
        float gz_rad = gz_dps * (M_PI / 180.0f);

        // 互补滤波更新
        Complementary_Update(&compFilter, gx_rad, gy_rad, gz_rad, ax, ay, az);

        // 获取欧拉角（度）
        float pitch, roll, yaw;
        Complementary_GetEuler(&compFilter, &pitch, &roll, &yaw);

        // OLED 显示
        OLED_NewFrame();
        char line[32];
        sprintf(line, "Pitch:%.1f", pitch);
        OLED_PrintASCIIString(0, 0, line, myFont, OLED_COLOR_NORMAL);
        sprintf(line, "Roll :%.1f", roll);
        OLED_PrintASCIIString(0, 16, line, myFont, OLED_COLOR_NORMAL);
        sprintf(line, "Yaw  :%.1f", yaw);
        OLED_PrintASCIIString(0, 32, line, myFont, OLED_COLOR_NORMAL);
        // 在OLED显示中添加GZ原始值
        sprintf(line, "GZ   :%.1f", gz_dps); //检测yaw相关值
        OLED_PrintASCIIString(0, 48, line, myFont, OLED_COLOR_NORMAL);
        OLED_ShowFrame();
        }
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
 void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
  if (htim->Instance == TIM2) {
    // 每10ms触发一次，设置数据就绪标志
    data_ready = 1;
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
