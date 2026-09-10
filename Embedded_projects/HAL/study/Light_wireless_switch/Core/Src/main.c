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
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// 工作模式
#define MODE_AC_COUPLING   0  // 交流耦合模式
#define MODE_DC_PULSE      1  // 直流脉冲模式
#define MODE_HV_PULSE      2  // 高压脉冲模拟
#define MODE_TEST          3  // 测试模式
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
// 全局变量
uint8_t currentMode = MODE_AC_COUPLING;
uint8_t lampState = 0;
uint32_t lastKeyPress = 0;
uint16_t pulseCounter = 0;
uint8_t debugEnabled = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
// 函数声明
void FloatingGroundTrigger(void);
void ACPulseMethod(void);
void DCPulseMethod(void);
void HighVoltageSimulate(void);
void TestPulse(void);
uint8_t CheckKeyPress(void);
void ChangeMode(void);
void Delay_us(uint32_t us);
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
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  // 初始化PA1为高电平
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);

  // 启动测试：发送一系列不同脉冲
  TestPulse();

  // 等待1秒
  HAL_Delay(1000);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    // 检测按键
    if (CheckKeyPress()) {
        pulseCounter++;

        // 根据当前模式选择触发方法
        switch (currentMode) {
            case MODE_AC_COUPLING:
                ACPulseMethod();
                break;
            case MODE_DC_PULSE:
                DCPulseMethod();
                break;
            case MODE_HV_PULSE:
                HighVoltageSimulate();
                break;
            case MODE_TEST:
                TestPulse();
                break;
        }

        // 更新灯状态
        lampState = !lampState;

        // 每5次按键切换模式
        if (pulseCounter % 5 == 0) {
            ChangeMode();
        }
    }

    // 系统状态指示：慢速闪烁表示运行中
    static uint32_t blinkTimer = 0;
    if (HAL_GetTick() - blinkTimer > 1000) {
        HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_1);
        blinkTimer = HAL_GetTick();
    }

    // 短暂延时
    HAL_Delay(10);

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
/**
  * @brief 方法1：交流耦合（最可能成功！）
  * 原理：产生高频交流信号，通过电容耦合
  */
void ACPulseMethod(void) {
    // 产生50个100KHz左右的方波
    for (int i = 0; i < 50; i++) {
        // 高电平约5微秒
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
        Delay_us(5);

        // 低电平约5微秒
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
        Delay_us(5);
    }

    // 最后保持高电平
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
}

/**
  * @brief 方法2：直流脉冲
  * 原理：长脉冲，通过电容充放电
  */
void DCPulseMethod(void) {
    // 电容充电
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
    HAL_Delay(1);

    // 放电脉冲（尝试不同时长）
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);

    // 测试不同脉冲宽度
    uint16_t pulseWidth = 10 + (pulseCounter % 10) * 10;  // 10-100ms
    HAL_Delay(pulseWidth);

    // 恢复高电平
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
}

/**
  * @brief 方法3：高压脉冲模拟
  * 原理：快速切换产生"电压尖峰"
  */
void HighVoltageSimulate(void) {
    // 快速产生几个尖峰脉冲
    for (int i = 0; i < 3; i++) {
        // 非常快速的脉冲（<1微秒）
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);

        // 极短延时（纳秒级近似）
        for (volatile int j = 0; j < 10; j++);

        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);

        // 短暂间隔
        HAL_Delay(1);
    }
}

/**
  * @brief 测试脉冲：遍历所有可能模式
  */
void TestPulse(void) {
    // 测试1：短脉冲
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
    HAL_Delay(100);

    // 测试2：中脉冲
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
    HAL_Delay(10);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
    HAL_Delay(100);

    // 测试3：长脉冲
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
    HAL_Delay(100);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
    HAL_Delay(100);

    // 测试4：交流脉冲
    for (int i = 0; i < 20; i++) {
        HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_1);
        HAL_Delay(5);
    }
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
}

/**
  * @brief 浮地触发方法（简化版）
  * 专门为没有接地的系统设计
  */
void FloatingGroundTrigger(void) {
    // 关键：使用不对称波形
    // 快速拉低，缓慢恢复

    // 快速拉低（模拟手指接触）
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);

    // 保持低电平（10-50ms）
    uint16_t lowTime = 20 + (pulseCounter % 5) * 10;
    HAL_Delay(lowTime);

    // 缓慢恢复（模拟手指离开）
    // 使用PWM方式缓慢恢复
    for (int i = 0; i < 10; i++) {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
        HAL_Delay(1);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
        HAL_Delay(1);
    }

    // 最后完全恢复高电平
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
}

/**
  * @brief 按键检测
  */
uint8_t CheckKeyPress(void) {
    static uint32_t lastTime = 0;

    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_RESET) {
        uint32_t now = HAL_GetTick();

        if (now - lastTime > 200) {  // 200ms消抖
            lastTime = now;

            // 等待释放
            while (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_RESET) {
                HAL_Delay(10);
            }

            return 1;
        }
    }
    return 0;
}

/**
  * @brief 切换工作模式
  */
void ChangeMode(void) {
    currentMode = (currentMode + 1) % 4;

    // 通过PA1闪烁指示当前模式
    for (int i = 0; i < currentMode + 1; i++) {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
        HAL_Delay(200);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
        HAL_Delay(200);
    }
}

/**
  * @brief 微秒级延时（近似）
  */
void Delay_us(uint32_t us) {
    // 72MHz系统时钟，1微秒约72个循环
    volatile uint32_t count = us * 72;
    while (count--) {
        __NOP();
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
  __disable_irq();
  while (1) {}
  /* USER CODE END Error_Handler_Debug */
}
