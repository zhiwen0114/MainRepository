#ifndef WS2812_SERVICE_H
#define WS2812_SERVICE_H

/*
 * 文件名：ws2812_service.h
 *
 * 文件定位：
 *   WS2812B 灯条服务层对外接口。
 *
 * 本模块隐藏 TIM PWM + DMA 的具体时序细节。
 * 应用层只需要调用 SetLeftTurn/SetRightTurn/SetHazard/AllOff，
 * 再在主循环中周期调用 Ws2812Service_Task()。
 */

#include <stdbool.h>
#include <stdint.h>

#include "stm32g4xx_hal.h"

/*
 * WS2812B 灯条服务模块。
 *
 * 当前版本实现左右两条转向灯：
 *   - 左灯条使用 TIM3_CH3。
 *   - 右灯条使用 TIM3_CH4。
 *   - 两侧都只驱动前 6 个灯。
 *   - 转向有效时：每 100ms 多亮一个黄色灯，全亮 100ms 后熄灭并重新循环。
 */

/*
 * 初始化 WS2812B 服务。
 *
 * htim:
 *   产生 WS2812B PWM 波形的定时器句柄，例如 &htim3。
 *
 * left_channel/right_channel:
 *   左右灯条对应的 TIM 通道，例如 TIM_CHANNEL_3、TIM_CHANNEL_4。
 */
void Ws2812Service_Init(TIM_HandleTypeDef *htim, uint32_t left_channel,
                                                 uint32_t right_channel);

/*
 * WS2812B 服务主任务。
 *
 * 调用位置：
 *   while(1) 中周期调用。
 *
 * 内部会根据当前模式推进流水动画或双闪动画，并在需要时启动 DMA 发送。
 */
void Ws2812Service_Task(void);

/* 设置左转流水灯开关。enable=true 开始左侧流水，false 请求左侧灭灯。 */
void Ws2812Service_SetLeftTurn(bool enable);

/* 设置右转流水灯开关。enable=true 开始右侧流水，false 请求右侧灭灯。 */
void Ws2812Service_SetRightTurn(bool enable);

/*
 * 设置双闪模式。
 *
 * 双闪优先级高于左右转向。
 * enable=true 时左右两侧同步闪烁；enable=false 时退出双闪。
 */
void Ws2812Service_SetHazard(bool enable);

/* 关闭所有 WS2812B 灯效，并发送全灭帧。 */
void Ws2812Service_AllOff(void);

/*
 * PWM DMA 完成回调入口。
 *
 * 由 HAL_TIM_PWM_PulseFinishedCallback() 分发调用。
 * 用于清除对应灯条的 dma_busy 状态，并处理 pending_off。
 */
void Ws2812Service_OnPwmFinished(TIM_HandleTypeDef *htim);

#endif
