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
#include "fdcan.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "../../BSP/can_bus.h"
#include "../../APP/dm_motor.h"
#include "../../APP/PID.h"
#include "VOFA_JustFloat.h"
#include "DBUS_2.h"
#include "math.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* CAN反馈允许的最大间隔，单位为毫秒。 */
#define MOTOR_FEEDBACK_TIMEOUT_MS 20U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* 主循环读取的DR16数据快照。 */
static DR16_Data_t dr16_data;
static bool dr16_online = false;


volatile uint8_t TEMP = 0;

static volatile uint32_t can_rx_count = 0U; //复制出来canbus.c的内部计数

//遥测计时
static uint32_t last_telemetry_tick = 0U;

static CanBus_RxFrame latest_can_frame;
static DmMotor_Feedback motor_feedback;

static uint32_t last_feedback_sequence = 0U;

/* 最近一次成功解析电机反馈的系统时刻，单位为毫秒。 */
static uint32_t last_feedback_tick = 0U;

static volatile uint8_t pid_update_in_flag = 0;

volatile uint8_t flag_count = 0;
static volatile uint8_t pid_update_out_flag = 0;

//临时缓冲和计时，用于发电脑
static float vofa_channels[8];

/* 收到并成功解析过反馈后才允许发送遥测。 */
static bool motor_feedback_valid = false;

/*
 * CAN总线和电机的运行状态。
 * ready表示CAN过滤器、外设启动和接收通知均配置成功；
 * enabled表示电机使能命令已成功放入CAN发送队列。
 * 发生运行期发送错误后会清除状态，防止继续使用失效链路控制电机。
 */
static bool can_bus_ready = false;
static bool motor_enabled = false;
/*
 * 运行期错误计数用于调试观察。
 * 错误只会停止对应功能，不再调用Error_Handler关闭全部中断。
 */
static uint32_t can_tx_error_count = 0U;
static uint32_t vofa_tx_error_count = 0U;

static Cascade_PID_TypeDef cascade_pid;

static float target_velocity = 0.0F;

/*
 * 保存PID输出，供VOFA遥测显示。
 */
static float last_torque_cmd = 0.0F;

/*
 * 多圈位置记录（增量累加法）。
 * 电机反馈的 position_rad 在 [-π, +π] 内环绕，
 * 跨越边界会跳变。这里通过修正增量来累加出连续位置。
 */
static float last_raw_position = 0.0F;    /* 上次的单圈位置 */
static float multi_turn_position = 0.0F;  /* 累加后的连续位置 */

/*
 * 串级PID的位置目标，单位rad。
 * 启动时不能直接设为0，否则电机会试图立即返回软件零点。
 */
static float target_position = 0.0F;

/*
 * 当前位置是否已经记录。
 * false表示还没有收到有效反馈，禁止启动位置环。
 */
static bool target_position_initialized = false;


/* 保存DR16硬件双缓冲启动结果，便于调试器观察。 */
static volatile HAL_StatusTypeDef dr16_init_status = HAL_ERROR;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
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

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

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
  MX_FDCAN1_Init();
  MX_USART2_UART_Init();
  MX_UART5_Init();
  MX_TIM7_Init();
  /* USER CODE BEGIN 2 */
  dr16_init_status = DR16_Init(&huart5);


  HAL_TIM_Base_Start_IT(&htim7);
  //1ms定时中断

  /*
   * CAN初始化按依赖顺序执行：过滤器成功后才能启动，
   * 启动成功后才能开启接收通知。任一步失败都保持can_bus_ready为false，
   * 主循环仍继续运行，以便通过VOFA观察状态并重新调试。
   */
  if ((CanBus_ConfigFilter(&hfdcan1, DM_MOTOR_MASTER_ID) == HAL_OK) &&
      (CanBus_Start(&hfdcan1) == HAL_OK) &&
      (CanBus_EnableRxNotification(&hfdcan1) == HAL_OK))
  {
    can_bus_ready = true;
  }

  /*
  * 初始化串级PID。
  * 位置环(外环)PD：ki=0，输出限幅为最大速度。
  * 速度环(内环)PI：kd=0，输出限幅为最大扭矩。
  * Kp/Ki/Kd 的具体数值后续通过VOFA+整定。
  */
  PID_Reset(&cascade_pid.outer);
  PID_Reset(&cascade_pid.inner);

  cascade_pid.outer.kp = 30.0F;
  cascade_pid.outer.ki = 0.0F;    /* 位置环不用积分 */
  cascade_pid.outer.kd = 1.4F;
  cascade_pid.outer.out_max =  30;
  cascade_pid.outer.out_min = -30;
  cascade_pid.outer.integral_max = 0.0F;

  cascade_pid.inner.kp = 0.4F;
  cascade_pid.inner.ki = 0.5F;
  cascade_pid.inner.kd = 0.0F;    /* 速度环不用微分 */
  cascade_pid.inner.out_max = 11;
  cascade_pid.inner.out_min = -11;
  cascade_pid.inner.integral_max = 2.0F;

  /* 只有CAN链路初始化成功后才允许发送电机使能命令。 */
  if (can_bus_ready)
  {
    if (DmMotor_Enable(&hfdcan1) == HAL_OK)
    {
      motor_enabled = true;
    }
    else
    {
      can_tx_error_count++;
    }
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    uint32_t now_tick = HAL_GetTick();

    if (now_tick%2000 == 0 ){
      target_position = multi_turn_position + 4.0F;

      //10.0F * sinf(2.0F * 3.1415926F * 0.4F *((float)now_tick / 1000.0F));
      }
    /*
     * 读一帧并比对sequence
     */
    if (pid_update_in_flag) {
      pid_update_in_flag = 0;

      /*
       * 第一步：读取最新CAN反馈。
       * 如果有新帧(sequence变化)，解析出位置、速度、扭矩。
       */
      if ( CanBus_ReadLatestFrame(&latest_can_frame) ) {
        if ( latest_can_frame.sequence != last_feedback_sequence ) {
          last_feedback_sequence = latest_can_frame.sequence;

          if (DmMotor_ParseFeedback(&latest_can_frame,&motor_feedback) ) {

            last_feedback_tick = now_tick;
            motor_feedback_valid = true; //解析成功标志

            float delta = motor_feedback.position_rad - last_raw_position;
            if (delta > DM_MOTOR_P_MAX) delta -= DM_MOTOR_P_MAX * 2.0F; //0到2PI 反转了一圈
            if (delta < -DM_MOTOR_P_MAX) delta += DM_MOTOR_P_MAX * 2.0F; //2PI到0 正转了一圈
            multi_turn_position += delta;
            last_raw_position = motor_feedback.position_rad;

            //第一次启动位置环后，把**位置作为位置目标
            //防止上电过大位置转动
            if (! target_position_initialized) {
              target_position = multi_turn_position + 0.0F;
              target_position_initialized = true;

              PID_Reset(&cascade_pid.outer);
              PID_Reset(&cascade_pid.inner);
            }
          }
        }
      }
      /*
       * 如果曾经收到过反馈，但超过20ms没有新反馈，
       * 说明CAN接收已经异常，不能继续用旧反馈计算PID。
       */
      if ( ((now_tick - last_feedback_tick) > MOTOR_FEEDBACK_TIMEOUT_MS))
      {
        motor_feedback_valid = false;
        last_torque_cmd = 0.0F;
        PID_Reset(&cascade_pid.outer);
        PID_Reset(&cascade_pid.inner);
      }

      /*
       * 第二步：反馈有效才执行串级PID。
       * 没有反馈时不能计算，否则基于零值算出错误输出。
       */
      if (can_bus_ready && motor_enabled && motor_feedback_valid&&target_position_initialized) {
        float dt = 0.005F;

        if (pid_update_out_flag == 1)
        {
          pid_update_out_flag = 0;

          cascade_pid.velocity_setpoint = PID_Calculate(
              &cascade_pid.outer,
              target_position,
              multi_turn_position,
              0.005F);
        }

        last_torque_cmd = PID_Calculate(
          &cascade_pid.inner,
          cascade_pid.velocity_setpoint,
          motor_feedback.velocity_rad_s,
          dt);

        //用于vofa观察
        target_velocity = cascade_pid.velocity_setpoint;

        //发送纯扭矩命令
        if (DmMotor_SendMit(
                &hfdcan1,
                0.0F,
                0.0F,
                last_torque_cmd) != HAL_OK)
        {
          /*
           * 发送队列满或CAN状态异常时停止软件控制。
           * 不进入Error_Handler，保留中断和VOFA遥测用于定位问题。
           */
          can_tx_error_count++;
          motor_enabled = false;
          motor_feedback_valid = false;
          last_torque_cmd = 0.0F;
          PID_Reset(&cascade_pid.outer);
          PID_Reset(&cascade_pid.inner);
        }
      }
    }


    // if (motor_feedback_valid &&
    //     ((now_tick - last_telemetry_tick) >= 5U))
    // {
    //   last_telemetry_tick = now_tick;
    //
    //   /* 位置外环：比较通道0和通道1。 */
    //   vofa_channels[0] = target_position;
    //   vofa_channels[1] = multi_turn_position;
    //
    //   /* 速度内环：比较通道2和通道3。 */
    //   vofa_channels[2] = target_velocity;
    //   vofa_channels[3] = motor_feedback.velocity_rad_s;
    //
    //   /* 力矩输出与反馈。 */
    //   vofa_channels[4] = last_torque_cmd;
    //   vofa_channels[5] = motor_feedback.torque_nm;
    //
    //   /* 转子温度。 */
    //   vofa_channels[6] = motor_feedback.rotor_temperature_c;
    //
    //   if (VofaJustFloat_Send(
    //           &huart2,
    //           vofa_channels,
    //           7U) != HAL_OK)
    //   {
    //     /* 遥测失败不应停止电机通信和系统中断，只记录次数。 */
    //     vofa_tx_error_count++;
    //   }
    // }
    /*
 * 每20 ms发送一次DR16接收状态。
 * 该测试不依赖电机反馈，因此即使CAN未运行也能观察遥控器。
 */
    if ((now_tick - last_telemetry_tick) >= 20U)
    {
      last_telemetry_tick = now_tick;
      dr16_online = DR16_Read(&dr16_data);

      /*
       * 摇杆减去中位值后，VOFA中应显示约-660至+660。
       * 摇杆居中时应接近0。
       */
      vofa_channels[0] =
          (float)((int32_t)dr16_data.channel[0] - (int32_t)DR16_CHANNEL_RAW_MID);
      vofa_channels[1] =
          (float)((int32_t)dr16_data.channel[1] - (int32_t)DR16_CHANNEL_RAW_MID);
      vofa_channels[2] =
          (float)((int32_t)dr16_data.channel[2] - (int32_t)DR16_CHANNEL_RAW_MID);
      vofa_channels[3] =
          (float)((int32_t)dr16_data.channel[3] - (int32_t)DR16_CHANNEL_RAW_MID);

      /*
       * 用十位和个位同时显示左右开关。
       * 例如13表示左开关为1、右开关为3。
       */
      vofa_channels[4] =
          (float)((uint32_t)dr16_data.switch_left * 10U +
                  (uint32_t)dr16_data.switch_right);

      vofa_channels[5] = (float)dr16_data.valid_frame_count;
      vofa_channels[6] = (float)dr16_data.invalid_frame_count;
      vofa_channels[7] = dr16_online ? 1.0F : 0.0F;

      if (VofaJustFloat_Send(
              &huart2,
              vofa_channels,
              8U) != HAL_OK)
      {
        vofa_tx_error_count++;
      }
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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

// void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart,
//                                 uint16_t Size)
// {
//   DR16_HandleRxEvent(huart, Size);
// }
//
// void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
// {
//   DR16_HandleError(huart);
// }

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM2 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  if (htim->Instance == TIM7) {
    pid_update_in_flag = 1;
    pid_update_out_flag = 1;
    // if (flag_count != 3) {
    //   flag_count ++ ;
    // }else {
    //   flag_count = 0;
    //
    // }
  }

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM2)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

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
