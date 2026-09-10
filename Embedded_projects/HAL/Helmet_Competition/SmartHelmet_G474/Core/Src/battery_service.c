#include "battery_service.h"

/*
 * 文件名：battery_service.c
 *
 * 文件定位：
 *   三串 18650 电池电压采样与换算实现。
 *
 * 当前硬件：
 *   3 串 18650 总电压 -> 电阻分压 -> ADC 测点为总电压的 1/4。
 *
 * 当前 CubeMX ADC 配置：
 *   - ADC1_IN1，也就是 PA0；
 *   - Regular group 由 TIM2_TRGO 触发；
 *   - Regular group 使用 DMA circular 循环搬运；
 *   - Regular group 开启 16x oversampling，并右移 4 位，相当于硬件平均；
 *   - Injected group 使用 software start，用于语音查询电量时主动插队采样。
 *
 * 为什么这样设计：
 *   普通轮询 ADC 会让 CPU 主动等待转换完成。
 *   G474 的 ADC + DMA + timer trigger 可以让电池电压在后台稳定刷新；
 *   语音查询 0x1B 时，再用 injected conversion 立即采样一次，避免返回过旧数据。
 */

#include <string.h>

/* ADC 参考电压。当前 G474 板 ADC 参考默认使用 3.3V 模拟电源。 */
#define BATTERY_ADC_VREF_V             3.30f

/* ADC 分辨率为 12 位，所以最大码值为 4095。 */
#define BATTERY_ADC_MAX_COUNTS         4095.0f

/* 测点是总电压 1/4 分压，因此还原总电池电压时乘以 4。 */
#define BATTERY_DIVIDER_RATIO          4.0f

/* 电池串数：18650 * 3 串联。 */
#define BATTERY_CELL_COUNT             3.0f

/* 粗略电量估算边界：3.0V/节视作 0%，4.2V/节视作 100%。 */
#define BATTERY_CELL_EMPTY_V           3.00f
#define BATTERY_CELL_FULL_V            4.20f

/*
 * ADC DMA 循环缓冲区长度。
 *
 * TIM2 当前 10Hz 触发一次 regular conversion。
 * 16 个样本约覆盖 1.6 秒，适合电池这种慢变量。
 *
 * 注意：
 *   每一个 DMA 样本本身已经是 ADC 硬件 oversampling 16x 后的平均结果，
 *   所以这里再对 16 个样本做平均，相当于进一步抑制电源和分压点抖动。
 */
#define BATTERY_DMA_SAMPLE_COUNT        16U

/* injected 主动采样等待超时。正常转换远小于 5ms，超时只用于异常保护。 */
#define BATTERY_INJECTED_TIMEOUT_MS     5U

/* 保存 CubeMX 初始化好的 ADC 句柄。 */
static ADC_HandleTypeDef *s_battery_adc = NULL;

/*
 * regular ADC DMA 循环缓冲区。
 *
 * HAL_ADC_Start_DMA() 的形参是 uint32_t*，但 CubeMX 配置 DMA 宽度为 halfword。
 * 因此这里实际用 uint16_t 存放 12 位 ADC 码值，启动 DMA 时做一次类型转换。
 */
static uint16_t s_regular_dma_buffer[BATTERY_DMA_SAMPLE_COUNT];

/* 最近一次有效电池状态。 */
static BatteryStatus s_status;

/*
 * s_regular_dma_running:
 *   true 表示 ADC regular + DMA 已经启动，等待 TIM2_TRGO 周期触发。
 *
 * s_regular_sample_seen:
 *   true 表示 DMA 至少发生过半满或全满回调，缓冲区里已经有可信样本。
 */
static bool s_regular_dma_running = false;
static volatile bool s_regular_sample_seen = false;

/*
 * s_regular_update_pending:
 *   ADC DMA 回调中置位，BatteryService_Task() 中清零并计算平均值。
 *
 * 为什么不在回调里直接算电压：
 *   ADC/DMA 回调属于中断上下文，应该尽量短。
 *   浮点换算和状态更新放到主循环任务里做，更稳。
 */
static volatile bool s_regular_update_pending = false;

/*
 * 限幅工具函数。
 *
 * 电量百分比估算时，线性公式可能算出小于 0 或大于 100 的值。
 * 这里统一压到合理范围。
 */
static float BatteryService_ClampFloat(float value, float min_value, float max_value)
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
 * 根据 ADC 平均原始值更新 s_status。
 *
 * raw_adc:
 *   0~4095 的 ADC 码值。
 */
static void BatteryService_UpdateStatusFromRaw(uint16_t raw_adc)
{
  float sense_v;
  float pack_v;
  float cell_v;
  float percent_f;

  sense_v = ((float)raw_adc / BATTERY_ADC_MAX_COUNTS) * BATTERY_ADC_VREF_V;
  pack_v = sense_v * BATTERY_DIVIDER_RATIO;
  cell_v = pack_v / BATTERY_CELL_COUNT;

  percent_f = (cell_v - BATTERY_CELL_EMPTY_V) *
              (100.0f / (BATTERY_CELL_FULL_V - BATTERY_CELL_EMPTY_V));
  percent_f = BatteryService_ClampFloat(percent_f, 0.0f, 100.0f);

  s_status.raw_adc = raw_adc;
  s_status.sense_voltage_v = sense_v;
  s_status.pack_voltage_v = pack_v;
  s_status.cell_voltage_v = cell_v;
  s_status.percent = (uint8_t)(percent_f + 0.5f);
  s_status.valid = true;
}

/*
 * 对 DMA 缓冲区做一次快照平均。
 *
 * DMA 可能正在后台写缓冲区。ADC 原始值是 16 位，单次读取在 Cortex-M 上是原子的；
 * 对电池电压这种慢变量来说，即使某个样本正好被 DMA 更新，平均值影响也可以忽略。
 */
static uint16_t BatteryService_AverageRegularDmaBuffer(void)
{
  uint32_t sum = 0U;

  for (uint32_t i = 0U; i < BATTERY_DMA_SAMPLE_COUNT; i++)
  {
    sum += s_regular_dma_buffer[i];
  }

  return (uint16_t)(sum / BATTERY_DMA_SAMPLE_COUNT);
}

/*
 * 启动 ADC regular DMA。
 *
 * 注意：
 *   这里只启动 ADC 和 DMA，真正的转换由 TIM2_TRGO 触发。
 *   因此 main.c 必须在 BatteryService_Init() 之后启动 TIM2。
 */
static bool BatteryService_StartRegularDma(void)
{
  if (s_battery_adc == NULL)
  {
    return false;
  }

  if (s_regular_dma_running)
  {
    return true;
  }

  memset(s_regular_dma_buffer, 0, sizeof(s_regular_dma_buffer));
  s_regular_sample_seen = false;
  s_regular_update_pending = false;

  if (HAL_ADC_Start_DMA(s_battery_adc,
                        (uint32_t *)s_regular_dma_buffer,
                        BATTERY_DMA_SAMPLE_COUNT) != HAL_OK)
  {
    s_regular_dma_running = false;
    return false;
  }

  s_regular_dma_running = true;
  return true;
}

void BatteryService_Init(ADC_HandleTypeDef *hadc)
{
  s_battery_adc = hadc;
  memset(&s_status, 0, sizeof(s_status));
  memset(s_regular_dma_buffer, 0, sizeof(s_regular_dma_buffer));
  s_regular_dma_running = false;
  s_regular_sample_seen = false;
  s_regular_update_pending = false;

  if (s_battery_adc == NULL)
  {
    return;
  }

  /*
   * G4 ADC 上电后建议先校准。
   *
   * 校准失败不进入 Error_Handler：
   *   电池检测是辅助功能，不能因为 ADC 临时异常让整机停住。
   */
  (void)HAL_ADCEx_Calibration_Start(s_battery_adc, ADC_SINGLE_ENDED);

  /*
   * 启动 regular DMA 后，ADC 会等待 TIM2_TRGO。
   * 如果这里失败，BatteryService_Task() 会继续尝试恢复启动。
   */
  (void)BatteryService_StartRegularDma();
}

bool BatteryService_UpdateNow(void)
{
  uint32_t raw;

  if (s_battery_adc == NULL)
  {
    return false;
  }

  /*
   * 语音查询电量时主动执行一次 injected conversion。
   *
   * injected group 独立于 regular DMA，适合“立即查询”场景：
   *   - regular DMA 负责后台慢速刷新；
   *   - injected conversion 负责用户问电量时立刻采一次。
   */
  if (HAL_ADCEx_InjectedStart(s_battery_adc) != HAL_OK)
  {
    return false;
  }

  if (HAL_ADCEx_InjectedPollForConversion(s_battery_adc, BATTERY_INJECTED_TIMEOUT_MS) != HAL_OK)
  {
    (void)HAL_ADCEx_InjectedStop(s_battery_adc);
    return false;
  }

  raw = HAL_ADCEx_InjectedGetValue(s_battery_adc, ADC_INJECTED_RANK_1);
  (void)HAL_ADCEx_InjectedStop(s_battery_adc);

  if (raw > 4095U)
  {
    raw = 4095U;
  }

  BatteryService_UpdateStatusFromRaw((uint16_t)raw);
  return true;
}

void BatteryService_Task(void)
{
  bool update_pending;

  if (s_battery_adc == NULL)
  {
    return;
  }

  if (!s_regular_dma_running)
  {
    (void)BatteryService_StartRegularDma();
    return;
  }

  /*
   * 从中断标志中取走一次“DMA 缓冲已有新数据”的通知。
   */
  __disable_irq();
  update_pending = s_regular_update_pending;
  s_regular_update_pending = false;
  __enable_irq();

  if (!update_pending || !s_regular_sample_seen)
  {
    return;
  }

  BatteryService_UpdateStatusFromRaw(BatteryService_AverageRegularDmaBuffer());
}

bool BatteryService_GetStatus(BatteryStatus *status)
{
  if (status == NULL || !s_status.valid)
  {
    return false;
  }

  *status = s_status;
  return true;
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc == s_battery_adc)
  {
    s_regular_sample_seen = true;
    s_regular_update_pending = true;
  }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc == s_battery_adc)
  {
    s_regular_sample_seen = true;
    s_regular_update_pending = true;
  }
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc == s_battery_adc)
  {
    s_regular_dma_running = false;
    s_regular_sample_seen = false;
    s_regular_update_pending = false;
    (void)HAL_ADC_Stop_DMA(s_battery_adc);
  }
}
