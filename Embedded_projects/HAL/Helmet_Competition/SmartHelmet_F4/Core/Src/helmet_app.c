/*
 * 文件名：helmet_app.c
 *
 * 文件定位：
 *   这是智能头盔工程的“应用层”实现文件。
 *   应用层不直接关心 LSM6DSO 的寄存器细节，也不直接关心 IMU 原始坐标怎么换算；
 *   它只使用 imu_service.c 输出的姿态量，然后决定外设应该如何动作。
 *
 * 当前实现的业务功能：
 *   1. 左右转头识别：水平向左/向右扭头后点亮对应转向灯。
 *   2. 回正灭灯：头部回到正前方附近后，关闭左右转向灯。
 *   3. 姿势不正提醒：前后俯仰角过大时，左右灯同时亮。
 *   4. 跌倒检测：先由 LSM6DSO 硬件 free-fall 中断提示失重，再在 3 秒内寻找撞击。
 *   5. 串口调试：通过 USART DMA 输出 IMU 数据、姿态角、状态机状态。
 *
 * 与 CubeMX 自动生成代码的关系：
 *   - main.c 负责初始化 HAL、时钟、GPIO、I2C、UART、TIM 等外设。
 *   - main.c 在初始化完成后调用 HelmetApp_Init()。
 *   - main.c 的 while(1) 中持续调用 HelmetApp_Task()。
 *   - TIM6 周期中断中调用 HelmetApp_OnTick10ms()，给应用层提供固定节拍。
 *   - gpio.h 中的 LED_LEFT/LED_RIGHT/LED_FALL/LSM6DSO_INT2 宏由 CubeMX 生成。
 *
 * 变量命名约定：
 *   - xxx_ms      : 单位为毫秒的时间量，例如 app_time_ms。
 *   - xxx_deg     : 单位为角度的角度量，例如 yaw_angle_deg。
 *   - xxx_dps     : 单位为 degree per second 的角速度，例如 last_yaw_rate_dps。
 *   - xxx_g       : 单位为 g 的加速度量，例如 acc_norm_g。
 *   - *_state     : 状态机当前状态，例如 fall_state、turn_state。
 *   - *_pending   : 已发生但还未被主循环消费的事件计数或标志，例如 tick_pending。
 *
 * 重要实时性约束：
 *   中断函数中只做非常短的事情，复杂逻辑都放回 HelmetApp_Task()。
 *   这样后期迁移到 FreeRTOS 时，也更容易改成“中断发通知，任务处理业务”的结构。
 */

#include "helmet_app.h"

/* LSM6DSO 底层驱动接口：负责初始化、采样和 free-fall 配置。 */
#include "bsp_lsm6dso.h"

/* CubeMX 生成的 GPIO 宏定义：LED_LEFT、LED_RIGHT、LED_FALL、LSM6DSO_INT2 等都在这里。 */
#include "gpio.h"

/* IMU 服务层：负责把原始 IMU 数据转换成姿态角、角速度等业务层可直接使用的量。 */
#include "imu_service.h"

/* fabsf()、atan2f() 这些浮点数学函数都在这里。 */
#include <math.h>

/* bool / true / false。 */
#include <stdbool.h>

/* 可变参数函数需要 va_list / va_start / va_end。 */
#include <stdarg.h>

/* vsnprintf() 用来把格式化文本写进缓冲区。 */
#include <stdio.h>

/* strlen()、memcpy() 需要 string.h。 */
#include <string.h>

/* TIM6 被配置成 10ms 节拍，所以每次节拍就代表 10ms 的时间推进。 */
#define APP_TICK_MS                  10U

/* 姿态打印周期，100ms 打一次，避免 115200 串口被日志打满。 */
#define PRINT_PERIOD_MS              100U

/*
 * 左右转头灯阈值。
 *
 * yaw_angle_deg 表示“相对开机正前方”的短时水平扭头角。
 *   >= +45° 认为明显左转头，亮左灯。
 *   <= -45° 认为明显右转头，亮右灯。
 *   进入后要回到 ±15° 才熄灯。
 *
 * 这种双阈值是滞回结构，目的是减少灯在边界附近抖动。
 */
#define YAW_LEFT_ON_DEG              45.0f
#define YAW_RIGHT_ON_DEG             (-45.0f)
#define YAW_CENTER_OFF_DEG           15.0f

/* yaw_angle_deg 的积分限幅，防止陀螺仪积分漂移累积得太大。 */
#define YAW_ANGLE_LIMIT_DEG          95.0f

/* yaw_rate_dps 小于这个值，认为水平扭头动作基本停止。 */
#define YAW_STILL_RATE_DPS           3.0f

/* 回到正中并静止超过这个时间，才允许把 yaw_angle_deg 慢慢拉回 0。 */
#define YAW_CENTER_ZERO_DELAY_MS     250U

/* 左右灯切换时保留一个很短的空窗，进一步抑制闪烁。 */
#define YAW_SWITCH_BLANK_MS          120U

/*
 * 姿势不正阈值。
 *
 * pitch_fwd_deg 表示前后俯仰角：
 *   超过 25° 认为姿势不正，左右灯一起亮。
 *   回到 12° 以内认为恢复正常。
 *
 * 同样采用滞回，避免在阈值附近来回跳。
 */
#define POSTURE_PITCH_ON_DEG         25.0f
#define POSTURE_PITCH_OFF_DEG        12.0f

/*
 * 上电时陀螺仪零偏校准参数。
 *
 * 采样 50 次，每次间隔 20ms，总计约 1 秒。
 * 要求头盔静止，是为了估计 gyro Y 轴的静止偏置。
 */
#define GYRO_BIAS_SAMPLE_COUNT       50U
#define GYRO_BIAS_SAMPLE_DELAY_MS    20U

/*
 * 跌倒检测参数。
 *
 * 你的新思路是三段式：
 *   1. LSM6DSO 先检测失重
 *   2. INT2 输出中断，STM32 收到后置位 free_fall_detected
 *   3. 主循环进入 FALL_WAIT_IMPACT
 *   4. 在 3 秒窗口内持续看 acc_norm
 *   5. 若 acc_norm > 2.5g，认为发生撞击，进入 FALL_CONFIRMED
 *   6. 否则 3 秒超时，回到 FALL_IDLE
 */
#define FALL_IMPACT_WINDOW_MS        3000U
#define FALL_IMPACT_THRESHOLD_G      2.5f

/*
 * FallState 是跌倒检测状态机。
 *
 * FALL_IDLE         : 空闲状态，等待失重中断。
 * FALL_WAIT_IMPACT  : 已检测到失重，等待后续撞击。
 * FALL_CONFIRMED    : 已确认跌倒，跌倒灯保持点亮。
 */
typedef enum {
  /* 空闲状态：还没有检测到有效失重事件。 */
  FALL_IDLE = 0,

  /* 等待撞击状态：已经检测到失重，正在 3 秒窗口内寻找加速度冲击。 */
  FALL_WAIT_IMPACT,

  /* 确认跌倒状态：失重后检测到撞击，PD14 跌倒灯保持点亮。 */
  FALL_CONFIRMED
} FallState;

/*
 * TurnState 是左右转向灯状态机。
 *
 * TURN_NONE  : 中间态，左右灯都不亮。
 * TURN_LEFT  : 进入左转头状态，左灯亮。
 * TURN_RIGHT : 进入右转头状态，右灯亮。
 */
typedef enum {
  /* 正方向状态：左右转向灯都不亮。 */
  TURN_NONE = 0,

  /* 左转状态：左转向灯亮，直到头部回正。 */
  TURN_LEFT,

  /* 右转状态：右转向灯亮，直到头部回正。 */
  TURN_RIGHT
} TurnState;

/*
 * app_uart 保存 main.c 传进来的 USART 句柄。
 * 所有串口调试都通过它发出去。
 */
static UART_HandleTypeDef *app_uart = NULL;

/* imu_ready 表示 IMU 是否初始化成功。失败时主任务直接返回。 */
static bool imu_ready = false;

/* posture_bad 表示当前是否处于“姿势不正”状态。 */
static bool posture_bad = false;

/*
 * free_fall_detected 是“失重事件待处理标志”。
 *
 * 它由 EXTI 中断置位，也可能由轮询 ALL_INT_SRC 读到后置位。
 * 主循环在进入 FALL_WAIT_IMPACT 时会消费这个标志。
 */
static volatile bool free_fall_detected = false;

/*
 * tick_pending 是 TIM6 节拍计数器。
 *
 * 每次 TIM6 中断到来，HelmetApp_OnTick10ms() 就让它加 1。
 * 主循环中 HelmetApp_Task() 会把它取走并清零。
 */
static volatile uint32_t tick_pending = 0;

/* fall_state 保存跌倒检测状态机的当前状态。 */
static FallState fall_state = FALL_IDLE;

/* fall_wait_start_ms 记录进入 FALL_WAIT_IMPACT 的时间点。 */
static uint32_t fall_wait_start_ms = 0;

/* turn_state 保存左右转向灯状态。 */
static TurnState turn_state = TURN_NONE;

/* yaw_still_ms 记录水平扭头角速度接近 0 的持续时间。 */
static uint32_t yaw_still_ms = 0;

/* switch_blank_until_ms 记录左右灯切换空窗结束时间。 */
static uint32_t switch_blank_until_ms = 0;

/*
 * app_time_ms 是应用层自己的逻辑时间。
 *
 * 它不是实时读取 HAL_GetTick()，而是在每个 10ms tick 到来时累加。
 * 这样状态机时间和采样节拍对齐，更容易理解。
 */
static uint32_t app_time_ms = 0;

/* print_elapsed_ms 记录距离上次打印已经过去多久。 */
static uint32_t print_elapsed_ms = 0;

/*
 * yaw_angle_deg 是水平扭头角的短时积分结果。
 *
 * 注意：LSM6DSO 没有磁力计，所以它不是绝对航向角。
 * 它只表示“相对正前方，短时间向左/右扭了多少”。
 */
static float yaw_angle_deg = 0.0f;

/* last_yaw_rate_dps 保存上一次 yaw_rate，用于梯形积分。 */
static float last_yaw_rate_dps = 0.0f;

/* acc_norm_g 保存当前加速度模长，跌倒碰撞检测会用到它。 */
static float acc_norm_g = 0.0f;

/*
 * tx_dma_buffer 是 DMA 串口发送缓冲区。
 *
 * DMA 发送期间，缓冲区内容不能被覆盖，所以不能使用局部数组。
 * 这里用 static 全局缓冲，保证 DMA 传输完成前内存一直有效。
 */
static uint8_t tx_dma_buffer[512];

/*
 * uart_tx_busy 表示当前 DMA 串口是否正在发送。
 *
 * true  : 上一帧日志还没发完，新日志直接丢弃。
 * false : 串口空闲，可以启动下一次 DMA 发送。
 */
static volatile bool uart_tx_busy = false;

/*
 * 尝试启动一次 DMA 串口发送。
 *
 * 参数说明：
 *   data : 要发送的数据首地址。
 *   len  : 要发送的数据长度，单位字节。
 *
 * 返回 true  表示 DMA 成功启动。
 * 返回 false 表示串口忙或参数无效或 HAL 启动失败。
 *
 * 为什么要先 memcpy 到 tx_dma_buffer：
 *   HAL_UART_Transmit_DMA() 启动后会立刻返回，真正的字节搬运由 DMA 控制器在后台完成。
 *   如果直接把局部数组传给 DMA，函数返回后局部数组失效，DMA 可能读到错误数据。
 *   所以这里统一复制到 static 全局缓冲区，确保 DMA 发送期间内存一直存在。
 */
static bool UartTryTransmitDma(const uint8_t *data, uint16_t len)
{
  if (app_uart == NULL || data == NULL || len == 0U || uart_tx_busy)
  {
    return false;
  }

  if (len > sizeof(tx_dma_buffer))
  {
    len = sizeof(tx_dma_buffer);
  }

  memcpy(tx_dma_buffer, data, len);
  uart_tx_busy = true;

  /*
   * HAL_UART_Transmit_DMA 是非阻塞发送：
   *   - 返回 HAL_OK 只代表 DMA 已经启动。
   *   - 真正发送完成后，HAL 会进入 HAL_UART_TxCpltCallback()。
   *   - uart_tx_busy 会在那里清零。
   */
  if (HAL_UART_Transmit_DMA(app_uart, tx_dma_buffer, len) != HAL_OK)
  {
    uart_tx_busy = false;
    return false;
  }

  return true;
}

/*
 * 发送固定字符串，不做格式化。
 *
 * text 使用 const char *，表示函数不会修改字符串内容。
 * 当前串口忙时，底层 UartTryTransmitDma() 会直接返回 false，本函数不重试。
 */
static void UartPrint(const char *text)
{
  size_t len;

  if (text == NULL)
  {
    return;
  }

  len = strlen(text);

  if (len > 65535U)
  {
    len = 65535U;
  }

  (void)UartTryTransmitDma((const uint8_t *)text, (uint16_t)len);
}

/*
 * 格式化串口打印，类似 printf。
 *
 * fmt 是格式字符串，例如 "x=%.2f\r\n"。
 * 后面的 ... 是可变参数，配合 va_list / vsnprintf 使用。
 *
 * 注意：
 *   为了避免阻塞主循环，这里仍然走 UART DMA。
 *   如果上一帧日志还没发完，本函数会直接丢弃本次日志。
 *   这对调试输出是可接受的，因为姿态数据每 100ms 都会再次打印。
 */
static void UartPrintf(const char *fmt, ...)
{
  va_list args;
  int len;

  if (uart_tx_busy)
  {
    return;
  }

  va_start(args, fmt);
  len = vsnprintf((char *)tx_dma_buffer, sizeof(tx_dma_buffer), fmt, args);
  va_end(args);

  if (len <= 0)
  {
    return;
  }

  if (len >= (int)sizeof(tx_dma_buffer))
  {
    len = sizeof(tx_dma_buffer) - 1;
  }

  uart_tx_busy = true;
  if (HAL_UART_Transmit_DMA(app_uart, tx_dma_buffer, (uint16_t)len) != HAL_OK)
  {
    uart_tx_busy = false;
  }
}

/*
 * 限幅工具函数，防止数值跑出合理范围。
 *
 * value     : 原始输入值。
 * min_value : 允许的最小值。
 * max_value : 允许的最大值。
 *
 * 用途：
 *   yaw_angle_deg 是陀螺仪积分得到的量，长期运行一定会有漂移。
 *   对它做限幅，可以避免一次异常数据让状态机进入不可恢复的大角度。
 */
static float ClampFloat(float value, float min_value, float max_value)
{
  if (value < min_value)
  {
    return min_value;
  }

  if (value > max_value)
  {
    return max_value;
  }

  return value;
}

/*
 * 重置水平扭头积分器和相关状态。
 *
 * 典型调用场景：
 *   - 系统初始化完成后。
 *   - 后期如果增加“长按按键重新校准正方向”，也应该调用这个函数。
 */
static void ResetYawTracker(void)
{
  yaw_angle_deg = 0.0f;
  last_yaw_rate_dps = 0.0f;
  yaw_still_ms = 0U;
  switch_blank_until_ms = 0U;
}

/*
 * 根据 yaw_rate_dps 更新水平扭头角。
 *
 * 这里采用的是梯形积分，不是简单的“角速度乘时间”。
 * 这样做的好处是稍微平滑一点，避免角速度瞬时噪声直接变成角度抖动。
 */
static void UpdateYawAngle(float yaw_rate_dps, uint32_t elapsed_ms)
{
  float dt_s = (float)elapsed_ms / 1000.0f;

  yaw_angle_deg += 0.5f * (last_yaw_rate_dps + yaw_rate_dps) * dt_s;
  yaw_angle_deg = ClampFloat(yaw_angle_deg, -YAW_ANGLE_LIMIT_DEG, YAW_ANGLE_LIMIT_DEG);
  last_yaw_rate_dps = yaw_rate_dps;

  if (fabsf(yaw_rate_dps) < YAW_STILL_RATE_DPS)
  {
    yaw_still_ms += elapsed_ms;
  }
  else
  {
    yaw_still_ms = 0U;
  }

  /*
   * 当已经回到正中附近且静止一段时间后，慢慢把 yaw_angle_deg 拉回 0。
   * 这个“缓慢归零”是为了抑制陀螺仪零偏积累。
   */
  if (fall_state == FALL_IDLE &&
      turn_state == TURN_NONE &&
      fabsf(yaw_angle_deg) < YAW_CENTER_OFF_DEG &&
      yaw_still_ms >= YAW_CENTER_ZERO_DELAY_MS)
  {
    yaw_angle_deg *= 0.70f;

    if (fabsf(yaw_angle_deg) < 0.5f)
    {
      yaw_angle_deg = 0.0f;
      last_yaw_rate_dps = 0.0f;
    }
  }
}

/*
 * 根据 yaw_angle_deg 更新左右转向灯状态机。
 *
 * 参数说明：
 *   now_ms : 当前应用层时间，单位 ms，用来判断切换空窗是否结束。
 *
 * 注意这里和跌倒状态机独立：跌倒状态机只管 PD14，
 * 转向状态机只管左右灯，两个逻辑不要混在一起。
 *
 * 状态机设计重点：
 *   - TURN_NONE 进入 TURN_LEFT/RIGHT 使用大阈值 45°。
 *   - TURN_LEFT/RIGHT 回到 TURN_NONE 使用小阈值 15°。
 *   - 左右直接切换必须经过 TURN_NONE 和一个短空窗，避免左右灯边界频闪。
 */
static void UpdateTurnSignal(uint32_t now_ms)
{
  if (turn_state == TURN_LEFT)
  {
    if (yaw_angle_deg <= YAW_CENTER_OFF_DEG)
    {
      turn_state = TURN_NONE;
      switch_blank_until_ms = now_ms + YAW_SWITCH_BLANK_MS;
    }
    return;
  }

  if (turn_state == TURN_RIGHT)
  {
    if (yaw_angle_deg >= -YAW_CENTER_OFF_DEG)
    {
      turn_state = TURN_NONE;
      switch_blank_until_ms = now_ms + YAW_SWITCH_BLANK_MS;
    }
    return;
  }

  if (now_ms < switch_blank_until_ms)
  {
    return;
  }

  if (yaw_angle_deg >= YAW_LEFT_ON_DEG)
  {
    turn_state = TURN_LEFT;
  }
  else if (yaw_angle_deg <= YAW_RIGHT_ON_DEG)
  {
    turn_state = TURN_RIGHT;
  }
}

/*
 * 根据前后俯仰角更新姿势不正状态。
 *
 * pitch_fwd_deg:
 *   前后俯仰角。绝对值变大代表明显低头或仰头。
 *
 * 姿势不正只看前后幅度，不看左右歪头，也不看水平扭头。
 */
static void UpdatePosture(float pitch_fwd_deg)
{
  if (fabsf(pitch_fwd_deg) > POSTURE_PITCH_ON_DEG)
  {
    posture_bad = true;
  }
  else if (fabsf(pitch_fwd_deg) < POSTURE_PITCH_OFF_DEG)
  {
    posture_bad = false;
  }
}

/*
 * 计算三轴加速度模长。
 *
 * 参数说明：
 *   acc_g : 加速度三轴数据，单位 g。
 *
 * acc_norm = sqrt(ax^2 + ay^2 + az^2)
 *
 * 正常静止时，这个值大约接近 1g。
 * 自由落体时，这个值会明显下降接近 0g。
 * 碰撞时，这个值会突然升高到大于 2.5g。
 */
static float CalcAccNorm(const AxisFloat *acc_g)
{
  return sqrtf(acc_g->x * acc_g->x +
               acc_g->y * acc_g->y +
               acc_g->z * acc_g->z);
}

/*
 * 跌倒状态机。
 *
 * 参数说明：
 *   now_ms             : 当前应用层时间，单位 ms。
 *   current_acc_norm_g : 当前三轴合加速度模长，单位 g。
 *
 * 这是本次新增的核心。
 *
 * 你的要求可以直接翻译成状态机：
 *   FALL_IDLE
 *     等待 LSM6DSO 的 free-fall 中断。
 *
 *   FALL_WAIT_IMPACT
 *     已经检测到失重，开始 3 秒撞击窗口。
 *     在这个窗口里持续看 acc_norm。
 *
 *   FALL_CONFIRMED
 *     3 秒内检测到明显撞击，确认跌倒。
 *     进入该状态后，PD14 保持点亮。
 *
 * 状态转换：
 *   1. free_fall_detected == true
 *      FALL_IDLE -> FALL_WAIT_IMPACT
 *
 *   2. FALL_WAIT_IMPACT 内 acc_norm_g > 2.5g
 *      FALL_WAIT_IMPACT -> FALL_CONFIRMED
 *
 *   3. FALL_WAIT_IMPACT 超过 3 秒没看到冲击
 *      FALL_WAIT_IMPACT -> FALL_IDLE
 */
static void UpdateFallState(uint32_t now_ms, float current_acc_norm_g)
{
  switch (fall_state)
  {
    case FALL_IDLE:
      /*
       * 空闲状态只关心一件事：是否收到了失重事件。
       * 收到后立刻进入等待撞击状态，并记录窗口起点。
       */
      if (free_fall_detected)
      {
        free_fall_detected = false;
        fall_state = FALL_WAIT_IMPACT;
        fall_wait_start_ms = now_ms;
      }
      break;

    case FALL_WAIT_IMPACT:
      /*
       * 等撞击状态下，每 10ms 看一次 acc_norm_g。
       * 如果出现明显冲击，说明失重后紧接着撞到了东西，进入确认状态。
       */
      if (current_acc_norm_g > FALL_IMPACT_THRESHOLD_G)
      {
        fall_state = FALL_CONFIRMED;
      }
      /*
       * 如果 3 秒窗口到期还没看到撞击，就认为这次失重不是有效跌倒，
       * 于是回到空闲状态，等待下一次事件。
       */
      else if ((now_ms - fall_wait_start_ms) >= FALL_IMPACT_WINDOW_MS)
      {
        fall_state = FALL_IDLE;
      }
      break;

    case FALL_CONFIRMED:
      /*
       * 确认状态是锁存态。
       * 当前验证阶段不做自动复位，保证 PD14 会稳定亮着。
       */
      break;

    default:
      fall_state = FALL_IDLE;
      break;
  }
}

/*
 * 把当前状态映射到 GPIO 输出。
 *
 * GPIO_PinState:
 *   GPIO_PIN_SET   表示输出高电平。
 *   GPIO_PIN_RESET 表示输出低电平。
 *
 * 这里假设 LED 是高电平点亮。如果你后续换成低电平点亮的模块，
 * 只需要在这一层统一反相，不要去改每个状态机。
 */
static void UpdateLeds(void)
{
  GPIO_PinState left = GPIO_PIN_RESET;
  GPIO_PinState right = GPIO_PIN_RESET;
  GPIO_PinState fall = GPIO_PIN_RESET;

  /*
   * 跌倒灯是独立指示灯。
   * 只有进入 FALL_CONFIRMED 后才亮，FALL_IDLE 和 FALL_WAIT_IMPACT 都保持灭。
   */
  if (fall_state == FALL_CONFIRMED)
  {
    fall = GPIO_PIN_SET;
  }

  /*
   * 左右转向灯和姿势不正灯的优先级关系：
   *   1. 姿势不正时，左右灯一起亮。
   *   2. 否则根据 turn_state 亮左或亮右。
   *   3. 跌倒灯独立控制，不参与左右灯的逻辑。
   */
  if (posture_bad)
  {
    left = GPIO_PIN_SET;
    right = GPIO_PIN_SET;
  }
  else if (turn_state == TURN_LEFT)
  {
    left = GPIO_PIN_SET;
  }
  else if (turn_state == TURN_RIGHT)
  {
    right = GPIO_PIN_SET;
  }

  HAL_GPIO_WritePin(LED_LEFT_GPIO_Port, LED_LEFT_Pin, left);
  HAL_GPIO_WritePin(LED_RIGHT_GPIO_Port, LED_RIGHT_Pin, right);
  HAL_GPIO_WritePin(LED_FALL_GPIO_Port, LED_FALL_Pin, fall);
}

/*
 * 串口打印当前 IMU 数据和状态机结果。
 *
 * sample:
 *   LSM6DSO BSP 层直接读出来的物理量，单位已经换算成 g/dps/℃。
 *
 * pose:
 *   IMU 服务层计算出来的业务姿态量，已经应用了安装坐标系和零偏处理。
 *
 * acc_norm_g 和 fall_state 会一起打印出来，方便你观察：
 *   - 是否真的先失重
 *   - 是否在 3 秒窗口内出现撞击
 *   - 状态机是否如预期从 WAIT 转到 CONFIRMED
 */
static void PrintPose(const Lsm6dsoSample *sample, const ImuPose *pose)
{
  UartPrintf("acc(g) X=%.3f Y=%.3f Z=%.3f norm=%.3f | gyro(dps) X=%.1f Y=%.1f Z=%.1f\r\n"
             "pose pitch=%.1f roll=%.1f yaw_rate=%.1f yaw_angle=%.1f posture=%d turn=%d fall=%d\r\n\r\n",
             sample->acc_g.x, sample->acc_g.y, sample->acc_g.z, acc_norm_g,
             sample->gyro_dps.x, sample->gyro_dps.y, sample->gyro_dps.z,
             pose->pitch_fwd_deg, pose->roll_right_deg, pose->yaw_rate_dps,
             yaw_angle_deg, posture_bad ? 1 : 0, (int)turn_state,
             (int)fall_state);
}

/*
 * 应用层初始化。
 *
 * hi2c:
 *   CubeMX 生成的 I2C 句柄，例如 &hi2c1。
 *
 * huart:
 *   CubeMX 生成的 UART 句柄，例如 &huart1。
 *
 * 只调用一次，通常在 main.c 完成外设初始化后执行。
 */
void HelmetApp_Init(I2C_HandleTypeDef *hi2c, UART_HandleTypeDef *huart)
{
  uint8_t who_am_i = 0;
  float gyro_y_bias = 0.0f;

  /* 保存 UART 句柄，后续所有日志都通过它输出。 */
  app_uart = huart;

  /* 第一条启动提示，用于验证串口 DMA 路径是否可用。 */
  UartPrint("BOOT UART DMA TEST 115200 8N1\r\n");

  /* 初始化 LSM6DSO，确认 WHO_AM_I 并设置基础采样参数。 */
  imu_ready = LSM6DSO_Init(hi2c, &who_am_i);
  if (!imu_ready)
  {
    UartPrintf("LSM6DSO ERROR, WHO_AM_I=0x%02X\r\n", who_am_i);
    HAL_GPIO_WritePin(LED_LEFT_GPIO_Port, LED_LEFT_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LED_RIGHT_GPIO_Port, LED_RIGHT_Pin, GPIO_PIN_SET);
    return;
  }

  /* 配置 free-fall 中断和路由。 */
  if (!LSM6DSO_ConfigFreeFall())
  {
    UartPrint("LSM6DSO free-fall config failed\r\n");
  }
  else
  {
    UartPrint("LSM6DSO free-fall INT2 enabled\r\n");
  }

  /* 初始化时跌倒灯先灭。 */
  HAL_GPIO_WritePin(LED_FALL_GPIO_Port, LED_FALL_Pin, GPIO_PIN_RESET);

  /* 上电后要求静止，开始 gyro Y 零偏校准。 */
  UartPrint("Keep helmet still, calibrating gyro Y...\r\n");

  /* 清空 IMU 服务层内部状态。 */
  ImuService_Reset();

  /* 50 次采样计算零偏。 */
  imu_ready = ImuService_CalibrateGyroY(GYRO_BIAS_SAMPLE_COUNT,
                                        GYRO_BIAS_SAMPLE_DELAY_MS,
                                        &gyro_y_bias);

  /* 初始化所有状态机状态。 */
  turn_state = TURN_NONE;
  posture_bad = false;
  free_fall_detected = false;
  fall_state = FALL_IDLE;
  fall_wait_start_ms = 0U;

  /* 应用时间从当前 HAL tick 开始。 */
  app_time_ms = HAL_GetTick();
  print_elapsed_ms = 0U;

  /* 水平扭头积分器清零。 */
  ResetYawTracker();

  UartPrintf("LSM6DSO %s, WHO_AM_I=0x%02X gyro_y_bias=%.2f dps\r\n",
             imu_ready ? "OK" : "GYRO_CAL_ERROR", who_am_i, gyro_y_bias);
}

/*
 * TIM6 10ms 节拍回调。
 *
 * 这个函数必须很短，只做“记账”。
 * 不要在这里读 I2C，不要在这里 printf，不要在这里做复杂状态判断。
 */
void HelmetApp_OnTick10ms(void)
{
  if (tick_pending < 100U)
  {
    tick_pending++;
  }
}

/*
 * 主循环任务函数。
 *
 * main.c 里 while(1) 会不断调用它。
 * 但它只有在 tick_pending > 0 时才真正执行一次业务更新。
 *
 * 当前结构仍然是“裸机主循环 + 定时节拍”：
 *   - 适合你现在验证功能。
 *   - 后期迁移 FreeRTOS 时，可以把这个函数体放进 IMU/App 任务。
 *   - tick_pending 可以替换成任务通知、信号量或软件定时器。
 */
void HelmetApp_Task(void)
{
  uint32_t ticks;
  uint32_t elapsed_ms;
  Lsm6dsoSample sample;
  ImuPose pose;
  bool ff_flag = false;

  if (!imu_ready)
  {
    return;
  }

  /*
   * 取走 tick_pending 并清零。
   *
   * 这段是临界区，因为 tick_pending 可能正在 TIM6 中断里被加 1。
   */
  __disable_irq();
  ticks = tick_pending;
  tick_pending = 0U;
  __enable_irq();

  if (ticks == 0U)
  {
    return;
  }

  /* 正常情况下 ticks = 1，也就是 10ms。 */
  elapsed_ms = ticks * APP_TICK_MS;

  /* 累加应用时间。 */
  app_time_ms += elapsed_ms;
  print_elapsed_ms += elapsed_ms;

  /* 读取一帧 LSM6DSO 原始数据。 */
  if (!LSM6DSO_ReadSample(&sample))
  {
    UartPrint("LSM6DSO read failed\r\n");
    return;
  }

  /* 计算三轴加速度模长，用于跌倒碰撞检测。 */
  acc_norm_g = CalcAccNorm(&sample.acc_g);

  /*
   * 双保险读 free-fall：
   *   1. EXTI 中断会直接把 free_fall_detected 置位。
   *   2. 这里再轮询 ALL_INT_SRC 的 ff_ia，防止中断线没接好时漏掉事件。
   */
  if (LSM6DSO_ReadFreeFallFlag(&ff_flag) && ff_flag)
  {
    free_fall_detected = true;
  }

  /* IMU 服务层把原始数据转换成姿态量。 */
  ImuService_Update(&sample, elapsed_ms, &pose);

  /* 更新水平扭头积分角。 */
  UpdateYawAngle(pose.yaw_rate_dps, elapsed_ms);

  /* 更新左右转向灯状态机。 */
  UpdateTurnSignal(app_time_ms);

  /* 更新姿势不正状态。 */
  UpdatePosture(pose.pitch_fwd_deg);

  /*
   * 更新跌倒状态机。
   *
   * 你给出的流程里，free-fall 之后要进入等待撞击窗口，
   * 然后在 3 秒内持续读取 acc_norm。
   */
  UpdateFallState(app_time_ms, acc_norm_g);

  /* 把状态映射成 GPIO 输出。 */
  UpdateLeds();

  /* 控制串口打印频率，不让日志抢走太多 CPU 时间。 */
  if (print_elapsed_ms >= PRINT_PERIOD_MS)
  {
    print_elapsed_ms = 0U;
    PrintPose(&sample, &pose);
  }
}

/*
 * EXTI 回调。
 *
 * LSM6DSO 的 INT2 接到 STM32 的 PE3 / EXTI3。
 * 当芯片发出 free-fall 中断时，HAL 会走到这里。
 *
 * GPIO_Pin:
 *   HAL 传入的触发引脚编号。必须判断是不是 LSM6DSO_INT2_Pin，
 *   因为工程里其他 EXTI 引脚也可能共用这个弱回调函数。
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == LSM6DSO_INT2_Pin)
  {
    /* 仅置位，不在中断里做复杂逻辑。 */
    free_fall_detected = true;

    /* 先把跌倒灯直接点亮，给用户一个最快的硬件反馈。 */
    HAL_GPIO_WritePin(LED_FALL_GPIO_Port, LED_FALL_Pin, GPIO_PIN_SET);
  }
}

/*
 * UART DMA 发送完成回调。
 *
 * DMA 发送结束后，HAL 会调用这里。
 * 这里的任务只有一个：把 uart_tx_busy 清掉，让下一条日志能发。
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == app_uart)
  {
    uart_tx_busy = false;
  }
}

/*
 * UART 错误回调。
 *
 * 一旦串口发生错误，也要清 busy。
 * 否则系统会误以为串口永远忙着，后续日志全部丢弃。
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart == app_uart)
  {
    uart_tx_busy = false;
  }
}
