/*
 * 文件名：ws2812_service.c
 *
 * 文件定位：
 *   WS2812B 可编程灯条服务层。
 *
 * 本文件负责：
 *   1. 把 RGB 颜色转换成 WS2812B 需要的 800kHz 单总线时序。
 *   2. 使用 TIM PWM + DMA 自动输出波形。
 *   3. 实现左转/右转流水灯。
 *   4. 实现双闪 hazard 模式。
 *
 * 本文件不负责：
 *   - 判断什么时候该左转、右转、双闪。
 *   - 判断姿态、雷达、跌倒等业务状态。
 *
 * 与应用层的关系：
 *   helmet_app.c 调用 Ws2812Service_SetLeftTurn/SetRightTurn/SetHazard()
 *   设置目标模式，本文件在 Ws2812Service_Task() 中按时间推进动画。
 *
 * WS2812B 核心原理：
 *   每颗灯需要 24bit 数据，发送顺序是 G、R、B。
 *   每个 bit 的周期约 1.25us。
 *   逻辑 1 和逻辑 0 的区别不是电平高低，而是高电平持续时间不同。
 */

#include "ws2812_service.h"

/* 当前每侧灯条只驱动前 6 颗灯。 */
#define WS2812_LED_COUNT             6U

/* 每颗 WS2812B 需要 24bit：G 8bit + R 8bit + B 8bit。 */
#define WS2812_BITS_PER_LED          24U

/*
 * reset/latch 槽位数量。
 *
 * WS2812B 一帧数据发完后，数据线保持低电平超过约 50us，
 * 灯珠才会把刚收到的数据锁存到输出。
 */
#define WS2812_RESET_SLOTS           48U

/* 一整帧 PWM DMA 数据长度 = LED 数据区 + reset 低电平区。 */
#define WS2812_FRAME_SLOTS           ((WS2812_LED_COUNT * WS2812_BITS_PER_LED) + WS2812_RESET_SLOTS)

/*
 * 当前 TIM3 时钟是 168MHz，ARR=209，所以 PWM 周期是：
 *   168MHz / (209 + 1) = 800kHz
 *   单个 bit 周期 = 1.25us
 *
 * WS2812B 的逻辑 1 需要较长高电平，逻辑 0 需要较短高电平。
 * CCR=134 约 0.80us 高电平，CCR=67 约 0.40us 高电平。
 */
#define WS2812_CODE_1                134U
#define WS2812_CODE_0                67U

/* 转向流水灯步进周期。每 100ms 多亮一颗灯。 */
#define WS2812_TURN_STEP_MS          100U

/*
 * 转向灯亮度。
 *
 * WS2812B 没有单独的“全局亮度寄存器”，亮度本质上就是 RGB 数值大小。
 * 当前左、右转向灯共用同一组黄色参数，保证两侧观感一致。
 */
#define WS2812_TURN_BRIGHTNESS_NUM   30U
#define WS2812_TURN_BRIGHTNESS_DEN   100U
#define WS2812_TURN_R                ((uint8_t)(255U * WS2812_TURN_BRIGHTNESS_NUM / WS2812_TURN_BRIGHTNESS_DEN))
#define WS2812_TURN_G                ((uint8_t)(255U * WS2812_TURN_BRIGHTNESS_NUM / WS2812_TURN_BRIGHTNESS_DEN))
#define WS2812_TURN_B                0U

#define WS2812_HAZARD_HALF_PERIOD_MS 500U

/*
 * 空闲灭灯刷新周期。
 *
 * WS2812B 是带锁存的灯珠：MCU 软件状态认为“灯已关”，不代表灯珠内部锁存值一定为 0。
 * 如果上电、复位、数据线毛刺或外部干扰让灯珠锁存了错误颜色，就需要重新发送一帧全灭数据。
 *
 * 当前策略：
 *   - 初始化后先请求发送全灭帧；
 *   - 空闲时每隔一段时间补发全灭帧；
 *   - 正在左转、右转、双闪时不做空闲灭灯刷新，避免干扰正常灯效。
 */
#define WS2812_IDLE_CLEAR_PERIOD_MS  1000U

/*
 * DMA 超时时间。
 *
 * 一帧 WS2812 数据实际只需要几百微秒。
 * 如果 5ms 还没收到 PWM DMA 完成回调，说明状态异常，任务会主动停止 DMA 并恢复。
 */
#define WS2812_DMA_TIMEOUT_MS        5U

/*
 * Ws2812Strip 描述一条灯带的全部运行状态。
 *
 * 为什么要做成结构体：
 *   左灯条和右灯条逻辑完全相同，只是 TIM 通道不同。
 *   用结构体可以复用同一套函数，避免复制两份左右灯代码。
 */
typedef struct {
  /* TIM PWM 通道，例如 TIM_CHANNEL_3 或 TIM_CHANNEL_4。 */
  uint32_t channel;

  /*
   * PWM DMA 缓冲区。
   *
   * 数组中每个 uint16_t 不是颜色值，而是一个 bit 对应的 PWM CCR 值。
   * DMA 会逐个把这些值写入 TIM CCR 寄存器，从而生成 WS2812B 时序。
   */
  uint16_t pwm_buf[WS2812_FRAME_SLOTS];

  /* true 表示这条灯带当前正在通过 DMA 发送一帧数据。 */
  bool dma_busy;

  /* true 表示这条灯带当前处于转向流水模式。 */
  bool turn_enable;

  /* true 表示缓冲区内容需要重新构建并发送。 */
  bool need_refresh;

  /*
   * pending_off 表示“需要灭灯，但当前 DMA 正忙，等 DMA 完成后再发灭灯帧”。
   *
   * 不能在 DMA 正在发送时直接改 pwm_buf，否则会破坏正在输出的 WS2812 波形。
   */
  bool pending_off;

  /* 当前流水动画已经点亮的灯珠数量，范围 0~WS2812_LED_COUNT。 */
  uint8_t lit_count;

  /* 上一次流水动画步进的 HAL tick。 */
  uint32_t last_step_ms;

  /* 当前 DMA 发送开始的 HAL tick，用于超时恢复。 */
  uint32_t dma_start_ms;
} Ws2812Strip;

/* TIM 句柄，通常是 &htim3。 */
static TIM_HandleTypeDef *s_htim = NULL;

/* 左侧灯条状态。 */
static Ws2812Strip s_left_strip;

/* 右侧灯条状态。 */
static Ws2812Strip s_right_strip;

/*
 * 当前正在发送 PWM DMA 的灯条。
 *
 * 虽然 TIM3_CH3 和 TIM3_CH4 是两个 PWM 通道，但它们共用同一个 TIM3 计数器和 HAL TIM 句柄。
 * 两条 WS2812 灯带同时启动 DMA 时，两个通道的 DMA 请求、完成回调、Stop_DMA 调用容易互相影响，
 * 表现为灯珠收到不完整或错位的 24bit 数据，最终出现颜色不定、正常指令被随机颜色干扰。
 *
 * 因此这里强制同一时刻只允许一条灯带发送一帧。单帧只有几百微秒，左右灯顺序发送肉眼不可见。
 */
static Ws2812Strip *s_active_transfer_strip = NULL;

/* hazard 双闪总开关。true 时左右转向动画被双闪模式接管。 */
static bool s_hazard_enable = false;

/* hazard 当前亮灭相位。true 表示双侧全亮，false 表示双侧全灭。 */
static bool s_hazard_on = false;

/* 上一次 hazard 相位翻转时间。 */
static uint32_t s_hazard_last_toggle_ms = 0U;

/* 上一次空闲全灭刷新时间。 */
static uint32_t s_idle_clear_last_ms = 0U;

/*
 * 把一个 8bit 颜色分量写成 8 个 PWM CCR 值。
 *
 * 参数：
 *   buf   : 指向 PWM 缓冲区当前位置。
 *   value : 要编码的 8bit 颜色值。
 *
 * 编码规则：
 *   bit 为 1 -> WS2812_CODE_1，占空比较高。
 *   bit 为 0 -> WS2812_CODE_0，占空比较低。
 */
static void Ws2812_WriteByte(uint16_t *buf, uint8_t value)
{
  for (uint8_t bit = 0U; bit < 8U; bit++)
  {
    *buf++ = ((value & (uint8_t)(0x80U >> bit)) != 0U) ? WS2812_CODE_1 : WS2812_CODE_0;
  }
}

static void Ws2812_SetPixel(Ws2812Strip *strip,
                            uint8_t index,
                            uint8_t red,
                            uint8_t green,
                            uint8_t blue)
{
  uint16_t *pixel_buf;

  if (strip == NULL || index >= WS2812_LED_COUNT)
  {
    return;
  }

  /*
   * WS2812B 的颜色发送顺序是 GRB，不是普通 RGB。
   * 所以这里按 G、R、B 依次写入 24 个 PWM 占空比。
   *
   * index * WS2812_BITS_PER_LED：
   *   定位到第 index 颗灯在 pwm_buf 中的起始位置。
   */
  pixel_buf = &strip->pwm_buf[index * WS2812_BITS_PER_LED];
  Ws2812_WriteByte(pixel_buf + 0U, green);
  Ws2812_WriteByte(pixel_buf + 8U, red);
  Ws2812_WriteByte(pixel_buf + 16U, blue);
}

static void Ws2812_ClearBuffer(Ws2812Strip *strip)
{
  if (strip == NULL)
  {
    return;
  }

  /*
   * 注意：WS2812B 的“灭灯”不是一直拉低数据线。
   * 每颗灯仍然必须收到 24 个逻辑 0，才能把 GRB 数据更新成 0。
   *
   * 所以 LED 数据区要填 WS2812_CODE_0。
   * 只有最后的 reset/latch 区才填 0，让数据线保持低电平超过 50us。
   */
  for (uint16_t i = 0U; i < (WS2812_LED_COUNT * WS2812_BITS_PER_LED); i++)
  {
    strip->pwm_buf[i] = WS2812_CODE_0;
  }

  for (uint16_t i = (WS2812_LED_COUNT * WS2812_BITS_PER_LED); i < WS2812_FRAME_SLOTS; i++)
  {
    strip->pwm_buf[i] = 0U;
  }
}

static void Ws2812_BuildTurnFrame(Ws2812Strip *strip, uint8_t lit_count)
{
  if (strip == NULL)
  {
    return;
  }

  /*
   * 先清成全灭帧，再把前 lit_count 颗改成黄色。
   */
  Ws2812_ClearBuffer(strip);

  if (lit_count > WS2812_LED_COUNT)
  {
    lit_count = WS2812_LED_COUNT;
  }

  for (uint8_t i = 0U; i < lit_count; i++)
  {
    Ws2812_SetPixel(strip, i, WS2812_TURN_R, WS2812_TURN_G, WS2812_TURN_B);
  }
}

static void Ws2812_ForceOutputLow(Ws2812Strip *strip)
{
  if ((strip == NULL) || (s_htim == NULL) || (strip->channel == 0U))
  {
    return;
  }

  /*
   * DMA 结束或异常停止后，把对应 CCR 明确写成 0。
   * 这样 PWM 输出处于低电平，避免数据线尾部残留高电平被 WS2812 误采样。
   */
  __HAL_TIM_SET_COMPARE(s_htim, strip->channel, 0U);
}

static bool Ws2812_StartTransfer(Ws2812Strip *strip)
{
  if ((strip == NULL) || (s_htim == NULL) || (strip->channel == 0U) || strip->dma_busy)
  {
    return false;
  }

  if (s_active_transfer_strip != NULL)
  {
    return false;
  }

  /*
   * 同一时刻只发一条灯带。
   * 启动前把计数器归零，确保第一位 WS2812 数据从完整 PWM 周期开始输出。
   */
  s_active_transfer_strip = strip;
  strip->dma_busy = true;
  strip->dma_start_ms = HAL_GetTick();
  __HAL_TIM_SET_COUNTER(s_htim, 0U);

  /*
   * HAL_TIM_PWM_Start_DMA 会启动定时器 PWM，并让 DMA 把 pwm_buf 逐项写入 CCR。
   * 这样 CPU 不需要手动翻转 GPIO，也能生成 WS2812B 要求的亚微秒时序。
   */
  if (HAL_TIM_PWM_Start_DMA(s_htim,
                            strip->channel,
                            (uint32_t *)strip->pwm_buf,
                            WS2812_FRAME_SLOTS) != HAL_OK)
  {
    strip->dma_busy = false;
    s_active_transfer_strip = NULL;
    Ws2812_ForceOutputLow(strip);
    return false;
  }

  return true;
}

static void Ws2812_InitStrip(Ws2812Strip *strip, uint32_t channel)
{
  if (strip == NULL)
  {
    return;
  }

  strip->channel = channel;
  strip->dma_busy = false;
  strip->turn_enable = false;
  strip->pending_off = false;
  strip->lit_count = 0U;
  strip->last_step_ms = HAL_GetTick();
  strip->dma_start_ms = 0U;
  /*
   * 初始化后请求发送一次全灭帧。
   * 只清软件缓冲区不足以关闭 WS2812，必须真的把 24bit 全 0 数据发到灯珠。
   */
  strip->need_refresh = true;
  Ws2812_ClearBuffer(strip);
}

static void Ws2812_SetTurn(Ws2812Strip *strip, bool enable)
{
  if (strip == NULL || strip->turn_enable == enable)
  {
    return;
  }

  strip->turn_enable = enable;
  strip->last_step_ms = HAL_GetTick();

  if (enable)
  {
    /*
     * turn 从 0 变成 1 时，立刻显示第一颗灯。
     * 如果从 0 开始计数，就会先空白 100ms，肉眼看起来像反应慢。
     */
    strip->pending_off = false;
    strip->lit_count = 1U;
    strip->need_refresh = true;
  }
  else
  {
    /*
     * turn 从 1 变成 0 时，要求马上灭灯。
     * 如果此时 DMA 正在发送上一帧，不能直接改 pwm_buf，否则会破坏正在发送的数据。
     * 因此先挂起一个 off 请求，等 DMA 完成后立刻发送全灭帧。
     */
    strip->lit_count = 0U;
    strip->pending_off = true;
    strip->need_refresh = true;
  }
}

static void Ws2812_AllOffStrip(Ws2812Strip *strip)
{
  if (strip == NULL)
  {
    return;
  }

  strip->lit_count = 0U;
  if (!strip->dma_busy)
  {
    Ws2812_ClearBuffer(strip);
    if (Ws2812_StartTransfer(strip))
    {
      strip->pending_off = false;
      strip->need_refresh = false;
    }
    else
    {
      /*
       * 如果另一条灯带正在发送，当前灭灯帧不能丢。
       * 保持 need_refresh=true，下一次 Task() 会继续尝试发送。
       */
      strip->need_refresh = true;
    }
  }
  else
  {
    strip->pending_off = true;
    strip->need_refresh = true;
  }
}

static void Ws2812_TaskStrip(Ws2812Strip *strip, uint32_t now_ms)
{
  if (strip == NULL || strip->channel == 0U)
  {
    return;
  }

  /*
   * 正常一帧 WS2812 数据只有几百微秒。
   * 如果 5ms 后 DMA 还没完成，说明 HAL 回调可能丢了或状态异常，强制停掉并允许下一帧重新发送。
   */
  if (strip->dma_busy && ((now_ms - strip->dma_start_ms) >= WS2812_DMA_TIMEOUT_MS))
  {
    (void)HAL_TIM_PWM_Stop_DMA(s_htim, strip->channel);
    strip->dma_busy = false;
    if (s_active_transfer_strip == strip)
    {
      s_active_transfer_strip = NULL;
    }
    Ws2812_ForceOutputLow(strip);
  }

  if (!strip->turn_enable)
  {
    if (strip->need_refresh && !strip->dma_busy)
    {
      Ws2812_AllOffStrip(strip);
    }
    return;
  }

  if ((now_ms - strip->last_step_ms) >= WS2812_TURN_STEP_MS)
  {
    strip->last_step_ms = now_ms;
    strip->need_refresh = true;

    /*
     * 状态序列：
     *   1,2,3,4,5,6,0,1,2...
     * 也就是全亮保持 100ms 后熄灭，随后重新从第一颗开始。
     */
    strip->lit_count++;
    if (strip->lit_count > WS2812_LED_COUNT)
    {
      strip->lit_count = 0U;
    }
  }

  if (strip->need_refresh && !strip->dma_busy)
  {
    Ws2812_BuildTurnFrame(strip, strip->lit_count);
    if (Ws2812_StartTransfer(strip))
    {
      strip->need_refresh = false;
    }
  }
}

static void Ws2812_ServiceDmaTimeout(Ws2812Strip *strip, uint32_t now_ms)
{
  if (strip == NULL || strip->channel == 0U)
  {
    return;
  }

  if (strip->dma_busy && ((now_ms - strip->dma_start_ms) >= WS2812_DMA_TIMEOUT_MS))
  {
    (void)HAL_TIM_PWM_Stop_DMA(s_htim, strip->channel);
    strip->dma_busy = false;
    if (s_active_transfer_strip == strip)
    {
      s_active_transfer_strip = NULL;
    }
    Ws2812_ForceOutputLow(strip);
  }
}

static void Ws2812_RefreshHazardStrip(Ws2812Strip *strip)
{
  if (strip == NULL || strip->channel == 0U || strip->dma_busy || !strip->need_refresh)
  {
    return;
  }

  Ws2812_BuildTurnFrame(strip, s_hazard_on ? WS2812_LED_COUNT : 0U);
  if (Ws2812_StartTransfer(strip))
  {
    strip->need_refresh = false;
  }
}

static void Ws2812_TaskHazard(uint32_t now_ms)
{
  /*
   * 双闪模式下，两侧灯带都由 hazard 统一控制。
   * 左右普通转向动画在 Ws2812Service_Task() 里不会再执行。
   */
  Ws2812_ServiceDmaTimeout(&s_left_strip, now_ms);
  Ws2812_ServiceDmaTimeout(&s_right_strip, now_ms);

  if ((now_ms - s_hazard_last_toggle_ms) >= WS2812_HAZARD_HALF_PERIOD_MS)
  {
    s_hazard_last_toggle_ms = now_ms;
    s_hazard_on = !s_hazard_on;
    s_left_strip.need_refresh = true;
    s_right_strip.need_refresh = true;
  }

  Ws2812_RefreshHazardStrip(&s_left_strip);
  Ws2812_RefreshHazardStrip(&s_right_strip);
}

static Ws2812Strip *Ws2812_FindStripByActiveChannel(TIM_HandleTypeDef *htim)
{
  if ((htim == NULL) || (htim != s_htim))
  {
    return NULL;
  }

  /*
   * HAL PWM DMA 完成回调只给 TIM 句柄，不直接告诉我们业务上是哪条灯带。
   * htim->Channel 保存当前触发回调的活动通道，因此用它映射回 s_left_strip/s_right_strip。
   */
  switch (htim->Channel)
  {
    case HAL_TIM_ACTIVE_CHANNEL_3:
      if (s_left_strip.channel == TIM_CHANNEL_3)
      {
        return &s_left_strip;
      }
      if (s_right_strip.channel == TIM_CHANNEL_3)
      {
        return &s_right_strip;
      }
      return NULL;

    case HAL_TIM_ACTIVE_CHANNEL_4:
      if (s_left_strip.channel == TIM_CHANNEL_4)
      {
        return &s_left_strip;
      }
      if (s_right_strip.channel == TIM_CHANNEL_4)
      {
        return &s_right_strip;
      }
      return NULL;

    default:
      return NULL;
  }
}

void Ws2812Service_Init(TIM_HandleTypeDef *htim, uint32_t left_channel, uint32_t right_channel)
{
  /*
   * 保存 TIM 句柄和左右通道。
   * TIM 的 PSC/ARR/PWM/DMA 配置由 CubeMX 完成，本模块只使用 HAL 接口启动 DMA。
   */
  s_htim = htim;

  /*
   * 初始化时只清空缓冲区，不主动启动 DMA。
   * 这样可以避免“上电先发一帧全灭，但 DMA 回调异常导致 busy 锁死”的问题。
   * 真正需要亮灯或灭灯时，再由 Task() 发出对应帧。
   */
  Ws2812_InitStrip(&s_left_strip, left_channel);
  Ws2812_InitStrip(&s_right_strip, right_channel);
  s_active_transfer_strip = NULL;
  s_hazard_enable = false;
  s_hazard_on = false;
  s_hazard_last_toggle_ms = HAL_GetTick();
  s_idle_clear_last_ms = s_hazard_last_toggle_ms;
}

void Ws2812Service_SetLeftTurn(bool enable)
{
  Ws2812_SetTurn(&s_left_strip, enable);
}

void Ws2812Service_SetRightTurn(bool enable)
{
  Ws2812_SetTurn(&s_right_strip, enable);
}

void Ws2812Service_SetHazard(bool enable)
{
  if (s_hazard_enable == enable)
  {
    return;
  }

  s_hazard_enable = enable;
  s_hazard_last_toggle_ms = HAL_GetTick();

  if (enable)
  {
    /*
     * 双闪优先级高于左右转向。
     * 进入双闪时先清掉左右流水状态，再让两侧立即全亮一帧。
     */
    s_left_strip.turn_enable = false;
    s_right_strip.turn_enable = false;
    s_left_strip.lit_count = 0U;
    s_right_strip.lit_count = 0U;
    s_left_strip.pending_off = false;
    s_right_strip.pending_off = false;
    s_hazard_on = true;
  }
  else
  {
    s_hazard_on = false;
  }

  s_left_strip.need_refresh = true;
  s_right_strip.need_refresh = true;
}

void Ws2812Service_AllOff(void)
{
  s_hazard_enable = false;
  s_hazard_on = false;
  s_left_strip.turn_enable = false;
  s_right_strip.turn_enable = false;
  Ws2812_AllOffStrip(&s_left_strip);
  Ws2812_AllOffStrip(&s_right_strip);
}

void Ws2812Service_Task(void)
{
  uint32_t now_ms = HAL_GetTick();

  if (s_hazard_enable)
  {
    Ws2812_TaskHazard(now_ms);
    return;
  }

  /*
   * 空闲状态下周期性补发全灭帧。
   * 这不会改变软件状态，只用于纠正 WS2812 灯珠因上电毛刺、复位残留、干扰导致的错误锁存颜色。
   */
  if (!s_left_strip.turn_enable &&
      !s_right_strip.turn_enable &&
      ((now_ms - s_idle_clear_last_ms) >= WS2812_IDLE_CLEAR_PERIOD_MS))
  {
    s_idle_clear_last_ms = now_ms;
    s_left_strip.need_refresh = true;
    s_right_strip.need_refresh = true;
  }

  Ws2812_TaskStrip(&s_left_strip, now_ms);
  Ws2812_TaskStrip(&s_right_strip, now_ms);
}

void Ws2812Service_OnPwmFinished(TIM_HandleTypeDef *htim)
{
  Ws2812Strip *strip = Ws2812_FindStripByActiveChannel(htim);

  if (strip == NULL)
  {
    return;
  }

  /*
   * 一帧发送完成后必须停止 PWM DMA。
   * 否则定时器/DMA 可能保持忙状态，下一帧无法重新启动。
   */
  (void)HAL_TIM_PWM_Stop_DMA(s_htim, strip->channel);
  strip->dma_busy = false;
  if (s_active_transfer_strip == strip)
  {
    s_active_transfer_strip = NULL;
  }
  Ws2812_ForceOutputLow(strip);

  if (strip->pending_off)
  {
    strip->pending_off = false;
    strip->need_refresh = true;
  }
}
