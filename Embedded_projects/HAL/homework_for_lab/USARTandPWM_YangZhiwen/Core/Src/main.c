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
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "string.h"
#include  "protocol.h"
#include  "Verify.h"
#include "string.h"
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
  volatile uint32_t cur_time = 0; //系统当前时间

  uint16_t max_light = 64;     // 0-64
  uint16_t max_duty = 999;     // 呼吸灯最大占空比
  uint8_t breath_rate = 2;     // PWM步长
  int16_t current_duty = 0;    //当前占空比 0-999（max）

  int8_t breath_direction = 1; // 变换正负来表示变亮还是变暗的状态
  uint8_t led_mode = 0;        // 0呼吸，1常亮，2常灭
  uint8_t update_time = 0;     //pwm更新时间（调频用）
  uint8_t target_time =2;
  //经调试，平衡了步长和更新时间后，现在目标时间即呼吸灯周期(s)，可直接修改此变量来控制周期


  #define RX_SIZE 32
  uint8_t rx_buffer1 [2] ;
  uint8_t rx_buffer2 [RX_SIZE];  //定义接受缓冲区数组
  uint32_t tx_buffer ;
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
  MX_DMA_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */

  HAL_TIM_Base_Start_IT(&htim2); //tim2之前设好了1ms中断，当计时器

  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  // 用channel1通道启动PWM输出 这里是用 PA6 输出的，此函数填（&句柄，channel名）

   //HAL_UART_Receive_IT(&huart1, (uint8_t*)rx_buffer1, 2); // 每次收 2 字节，触发中断接收

   HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rx_buffer2, sizeof(rx_buffer2));//串口不定长数据接收
  //第三个参数是最大接收，设rx_buffer2防止过大
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */


  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    { //************轮询：不能跟中断同时使用 **************
      //
      //
      // //这个函数是检查huart1是否收到数据
      //   /*UART_FLAG_RXNE：标志位枚举值，
      //    *含义是「接收数据寄存器非空（Receive Data Register Not Empty）
      //    *当串口收到 1 字节数据并写入接收寄存器时，该标志位会被硬件置 1； */
      // if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_RXNE)) {
      //
      //       /*每次读 huart1.Instance->DR：
      //        *返回当前最早收到的那个字
      //        *硬件自动清除该字节，并更新 RXNE（如果还有数据，RXNE 仍为 1）
      //        */
      //   uint8_t byte1 = (uint8_t)(huart1.Instance->DR & 0xFF);
      //   uint32_t time = HAL_GetTick(); //超时
      //   while (!__HAL_UART_GET_FLAG(&huart1, UART_FLAG_RXNE)) {
      //     if (HAL_GetTick() - time > 5) break;
      //   };
      //   //while在这里拖延时间，等结果为假，也就是有第二个数据才进行下一步
      //
      //   uint8_t byte2 = (uint8_t)(huart1.Instance->DR & 0xFF);
      //
      //   Led1Cmd cmd;
      //   cmd.is_light = byte1;
      //   cmd.verify = byte2;
      //   if (calcVerify(&cmd))
      //   {
      //     led_mode = (cmd.is_light % 2 == 1) ? 1 : 2;
      //     //is_light为偶数则mode为2，奇数为1
      //   }
      // }
    }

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

//这里我用tim2的1ms定时中断，在中断里写呼吸灯和100msDMA定时发送
void HAL_TIM_PeriodElapsedCallback (TIM_HandleTypeDef* htim)
{
    if (htim == &htim2 )
    {
      cur_time++;

      static uint32_t last_send = 0; //局部变量 上次发送时间
      if (cur_time - last_send >= 100)
      {
        tx_buffer = cur_time;
        //HAL_UART_Transmit_DMA(&huart1, (uint8_t*)&tx_buffer, 4);
        //这里有一个强制转换成指向uint8_t的指针,把缓冲直接变成地址,然后函数从这个地址开始读4字节
        //这里先把dma发送注释掉，启用的时候删去注释即可
        last_send = cur_time; //更新时间
      }

      if (led_mode == 0) {
        update_time ++;
       if (update_time == target_time) {

         current_duty += breath_direction * breath_rate;
        //占空比的变化加等于 方向*步长

        // 到达最大值（ARR=999，所以最大 CCR 不能超过 999）
        // 这里ARR是定时器自动重载值,超过会重载
        // 最大CCR就是占空比的最大值，不能超过定时器重载值

         uint16_t target_duty =  (current_duty * max_light) / 64;
         //因为直接改变最大空占比会导致周期和最大亮度同时改变，所以此处设置目标空占比
         //注意到控制最大亮度的数据是6位和7位二进制，就是0-63和0-127，
         //所以把target_duty设成 当前占空比*最大亮度/64，最大亮度范围就是64
         //刚开始写呼吸灯就几个变量，为了实现功能一直在改改加加，这一块调了好久。。
        if (current_duty > max_duty)
        {
          current_duty -= breath_rate;
          breath_direction = -1;  //方向设为变暗
        }
        // 到达最小值
        else if (current_duty <= 0)
        {
          current_duty = 0;
          breath_direction = 1;  //方向设为变亮
        }
         // 更新 PWM 占空比为target_duty （PA6 => TIM3_CH1）
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, target_duty);
        //这里是一个宏命令，（句柄地址，tim通道，赋值）
        //在运行时设置 TIM 捕获比较寄存器的值，而无需再次调用 ConfigChannel 函数。

         update_time = 0; //更新时间
      }
      }
      if (led_mode == 1) {
        current_duty = 999; //约等于常亮
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, current_duty);
      }
      if (led_mode == 2) {
        current_duty = 0;   //常灭
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, current_duty);
      }

    }
}

// void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
// {
//   if (huart == &huart1)
//   {
//     Led1Cmd cmd;
//     cmd.is_light = rx_buffer1[0];
//     cmd.verify = rx_buffer1[1];
//
//     if (calcVerify(&cmd)) // 校验通过
//     {
//       if (cmd.is_light % 2 == 1) // 是奇数 灯亮
//         led_mode = 1; // 常亮
//       else
//         led_mode = 2; // 常灭
//     }
//
//     HAL_UART_Receive_IT(&huart1,(uint8_t*)rx_buffer1, 2);
//         /* UART 中断接收有个特性：
//          * 一次 HAL_UART_Receive_IT() 调用仅触发一次 “指定长度” 的接收中断——
//          * 当 2 个字节接收完成后，中断会自动关闭，若不重新调用该函数，
//          * 后续数据无法再通过中断接收，可能导致接收流程 “卡住”。
//          */
//   }
// }

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
//接收事件函数，与串口不定长接收配合，Size = 本次接受的字节数

  if (huart == &huart1) {
    if (rx_buffer2[0]== 0xAD) { //检验包头

      LightCmd maxlight ;  //位运算提出数据包和校验位
      maxlight.light_cmd.id = ( rx_buffer2[1] >>6 ) & 0x03;//0000 0011
      maxlight.light_cmd.light = rx_buffer2[1] & 0x3F;     //0011 1111
      maxlight.verify = rx_buffer2[2];

      //这里校验函数直接返回true或false，用于条件判断
      if (verify_light(&maxlight)) {
        max_light = maxlight.light_cmd.light+1;
        //六位二进制能表示0-63共64个数，这里用数据+1得到最大亮度百分比数据
      }


    }else if (rx_buffer2[0]== 0xAE) {
      Speedcmd maxspeed ;
      maxspeed.speed_cmd.id = ( rx_buffer2[1] >>6 ) & 0x03; //0000 0011
      maxspeed.speed_cmd.speed = rx_buffer2[1] & 0x3F;      //0011 1111
      maxspeed.verify = rx_buffer2[2];
      if (verify_speed(&maxspeed)) {
        target_time = maxspeed.speed_cmd.speed/10;
        //这里表示频率的数据也是0-63，直接/10表示周期s吧
      }


    }else if (rx_buffer2[0]== 0xAF) {
      LEDcmd led;
      led.led_cmd.id = ( rx_buffer2[1] >>6 ) & 0x03; //0000 0011
      led.led_cmd.light = ( rx_buffer2[1]<<1 & 0x7E) //0111 1110
                        | ( rx_buffer2[2] >> 7 );
      led.led_cmd.speed =   rx_buffer2[2] & 0x7F;    //0111 1111
      led.verify = rx_buffer2[3];
      if (verify_led(&led)) {
         max_light=led.led_cmd.light/2+1; //调最大亮度
         target_time = led.led_cmd.speed/20;  //调周期时间
      }

    }
  }
   HAL_UART_DMAStop(&huart1);
   HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rx_buffer2, sizeof(rx_buffer2));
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
