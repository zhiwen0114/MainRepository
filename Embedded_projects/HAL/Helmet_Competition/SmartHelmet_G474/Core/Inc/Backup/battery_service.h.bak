#ifndef BATTERY_SERVICE_H
#define BATTERY_SERVICE_H

/*
 * 文件名：battery_service.h
 *
 * 文件定位：
 *   三串 18650 电池电压采样服务层对外接口。
 *
 * 硬件前提：
 *   - 电池为 18650 * 3 串联；
 *   - ADC 测点接在总电池电压的 1/4 分压处；
 *   - 当前 CubeMX 配置为 PA0 / ADC1_IN1。
 *
 * 当前 ADC 工作方式：
 *   1. TIM2 以 10Hz 产生 TRGO；
 *   2. ADC1 regular group 收到 TIM2_TRGO 后采样 PA0；
 *   3. ADC regular 结果通过 DMA circular 自动写入本模块内部缓冲区；
 *   4. ADC 硬件 oversampling 16x，右移 4 位，先做一层硬件平均；
 *   5. 语音查询电量时，使用 ADC injected group 软件触发，立即主动采样一次。
 *
 * 本模块只负责：
 *   1. 启动并维护 ADC regular DMA 后台采样；
 *   2. 在主循环中处理 DMA 新样本，把 ADC 原始值换算为分压点电压、总电池电压、单节等效电压；
 *   3. 在语音查询电量时执行 injected 主动采样；
 *   4. 粗略估算电量百分比。
 *
 * 本模块不负责：
 *   - 语音播报协议；
 *   - 低电量告警策略；
 *   - 充电管理。
 */

#include "stm32g4xx_hal.h"

#include <stdbool.h>
#include <stdint.h>

/*
 * BatteryStatus 是应用层读取电池状态时使用的数据结构。
 *
 * raw_adc:
 *   ADC 12 位原始值，范围 0~4095。
 *
 * sense_voltage_v:
 *   ADC 引脚实际测到的分压点电压。
 *
 * pack_voltage_v:
 *   根据 1/4 分压还原得到的三串总电池电压。
 *
 * cell_voltage_v:
 *   pack_voltage_v / 3，便于观察单节等效电压。
 *
 * percent:
 *   按 3.0V/节 到 4.2V/节线性估算的电量百分比。
 *   这不是严格 SOC，只用于语音/界面上的粗略显示。
 *
 * valid:
 *   true 表示至少成功采样过一次。
 */
typedef struct {
  uint16_t raw_adc;
  float sense_voltage_v;
  float pack_voltage_v;
  float cell_voltage_v;
  uint8_t percent;
  bool valid;
} BatteryStatus;

/*
 * 初始化电池采样服务。
 *
 * hadc:
 *   CubeMX 生成的 ADC 句柄，当前应传入 &hadc1。
 */
void BatteryService_Init(ADC_HandleTypeDef *hadc);

/*
 * 电池服务周期任务。
 *
 * 建议在 main.c 的 while(1) 中周期调用。
 *
 * 注意：
 *   这里不会主动轮询 ADC。
 *   ADC regular conversion 由 TIM2_TRGO 触发，DMA 回调只置位标志；
 *   BatteryService_Task() 看到有新 DMA 数据后，才在主循环中计算平均值和电压。
 */
void BatteryService_Task(void);

/*
 * 立即执行一次电池采样。
 *
 * 用途：
 *   语音查询电量时，可以通过 ADC injected group 主动采一次，避免返回很旧的数据。
 *
 * 返回 true:
 *   injected 采样成功，最近电量状态已更新。
 *
 * 返回 false:
 *   ADC 未初始化、启动失败或超时。
 */
bool BatteryService_UpdateNow(void);

/*
 * 读取最近一次电池状态。
 *
 * status:
 *   输出参数。
 *
 * 返回 true:
 *   已经有有效采样数据。
 *
 * 返回 false:
 *   尚未成功采样或参数为空。
 */
bool BatteryService_GetStatus(BatteryStatus *status);

#endif /* BATTERY_SERVICE_H */
