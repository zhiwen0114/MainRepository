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
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdlib.h"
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
volatile uint8_t uart_rx_buf[1] = {0};
 uint8_t buffer = 0;
volatile uint32_t sys_tick_ms = 0; // 全局毫秒计时器，在TM3自增

volatile int16_t target_pwm = 0;   // 目标PWM（由按键/串口/CAN直接赋值）
volatile int16_t current_pwm = 0;  // 当前实际输入

volatile int16_t set_maxpwm = 100;
volatile uint8_t gear = 0;
const int16_t PWM_TABLE[4] = {0,25,50,75};
int8_t rate = 1;

volatile uint8_t Keystate =0; // 0默认状态 1消抖中 2确认按下
// 按键状态机: 0=释放, 1=按下消抖中, 2=确认按下(等待释放)
volatile uint8_t Key_State = 0;
volatile uint8_t Key_Cnt = 0;
volatile uint8_t KeyPressedFlag = 0;


volatile uint16_t led_timer = 0;   // LED特效专用计时器(ms)
volatile uint8_t  led_step = 0;

CAN_TxHeaderTypeDef txHeader;
uint32_t txMailbox;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void Set_PWM(int16_t test_pwm) {

  if (test_pwm < -99) { test_pwm = -99 ; rate = 1 ; }
  if (test_pwm > 99) { test_pwm = 99; rate = -1 ; }

  if (test_pwm > 0) {
    HAL_GPIO_WritePin(GPIOA,GPIO_PIN_9,GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOA,GPIO_PIN_10,GPIO_PIN_RESET);
  }
  else {
    HAL_GPIO_WritePin(GPIOA,GPIO_PIN_9,GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA,GPIO_PIN_10,GPIO_PIN_SET);
  }
  __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_1,abs(test_pwm));
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
  // if (htim->Instance == TIM2) {
  //   set_pwm += rate;
  //   Set_PWM(set_pwm);
  // }
  if (htim->Instance == TIM3) {
    sys_tick_ms++;

    // === 标准按键状态机消抖 ===
    switch (Key_State) {
      case 0: // 空闲状态，检测到低电平进入消抖
        if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_2) == GPIO_PIN_RESET) {
          Key_Cnt = 0;
          Key_State = 1;
        }
        break;

      case 1: // 消抖确认阶段 (连续20ms低电平才算有效)
        if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_2) == GPIO_PIN_RESET) {
          if (++Key_Cnt >= 20) {
            KeyPressedFlag = 1; // 仅在此刻产生一次有效标志
            Key_State = 2;      // 进入等待释放状态
          }
        } else {
          Key_State = 0; // 消抖期间弹起，复位
        }
        break;
      case 2: // 等待按键完全释放
        if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_2) == GPIO_PIN_SET) {
          Key_State = 0; // 确认释放，回到空闲
        }
        break;
    }

    static uint16_t ramp_cnt = 0; //电机平滑调速
    if (++ramp_cnt >= 100) {
      ramp_cnt = 0;  //每100ms加1或-1
      if (current_pwm < target_pwm) {
        current_pwm ++;
      }else if (current_pwm > target_pwm) {
        current_pwm --;
      }
      Set_PWM(current_pwm);
    }
  }
}

void LED_Effect_Update(void) {
  static uint32_t last_tick = 0;
  uint32_t dt = sys_tick_ms - last_tick;
  if (dt < 10) return; //小于10ms直接退出灯光更新函数
  last_tick = sys_tick_ms;
  led_timer += dt;

  switch (gear) {
    case 0: // 停转 -> 熄灭
      __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0);
      led_timer = 0;
      break;

    case 1: // 25% -> 慢速呼吸灯 (周期2s)
    {
      uint16_t phase = led_timer % 2000; //到两秒就重置led_timer
      uint8_t brightness; //亮度
      if (phase < 1000) brightness = phase * 99 / 1000; //转换成1秒内的占比*ARR
      else     brightness = (2000 - phase) * 99 / 1000; //直接用2000-可以做到渐渐变暗
      __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, brightness);
      break;
    }

    case 2: // 50% -> 双闪 (亮100-灭100-亮100-灭200 = 0.5s)
    {
      uint16_t phase = led_timer % 500;
      uint8_t on = ((phase < 100) || (phase >= 200 && phase < 300));
      __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, on ? 99 : 0);
      break;
    }

    case 3: // 75% -> 常亮
      __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 99);

      break;
  }
}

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
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_CAN_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  //HAL_TIM_Base_Start_IT(&htim2);
  HAL_TIM_Base_Start_IT(&htim3);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  HAL_UART_Receive_DMA(&huart1,uart_rx_buf,sizeof(uart_rx_buf));
  Set_PWM(0);
  target_pwm = 0;
  current_pwm = 0;

  CAN_Filter_Init_AllPass();
  HAL_CAN_Start(&hcan);
  HAL_CAN_ActivateNotification(&hcan,CAN_IT_RX_FIFO0_MSG_PENDING);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (KeyPressedFlag) {
      KeyPressedFlag = 0; // 清除按键标志
      gear = (gear+1)%4; //把状态顺延到下一个
      target_pwm = PWM_TABLE[gear];//查表设电机的pwm
       led_timer = 0;

    }
    if (uart_rx_buf[0] != 0) {
      if (buffer != uart_rx_buf[0]) {
        buffer = uart_rx_buf[0];
        uint8_t new_gear = uart_rx_buf[0]-0x01; //因为gear和uart的命令差了 1
        gear = new_gear;
        target_pwm = PWM_TABLE[gear];
        led_timer = 0;
        uart_rx_buf[0] = 0;
      }
    }
    LED_Effect_Update(); //始终轮询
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
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
  CAN_RxHeaderTypeDef RxHeader;
  uint8_t RxData[8];

  // 获取数据
  if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &RxHeader, RxData) == HAL_OK) {
    // 假设 A 板发送的数据格式：Data[0] 为档位 (0~3)
    uint8_t received_gear = RxData[0];

    if (received_gear <= 3) {
      gear = received_gear;
      target_pwm = PWM_TABLE[gear]; // 更新目标值，触发平滑调速
      led_timer = 0;                // 重置灯光特效
    }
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
