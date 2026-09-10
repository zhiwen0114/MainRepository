#ifndef RADAR_SERVICE_H
#define RADAR_SERVICE_H

/*
 * 文件名：radar_service.h
 *
 * 文件定位：
 *   LD2451 雷达服务层对外接口。
 *
 * 该服务层把“串口收帧 + 协议解析 + 靠近判断”封装起来。
 * 应用层无需直接解析 LD2451 帧，只需要查询 RadarService_IsApproachActive()。
 */

#include "stm32g4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

/*
 * RadarDebugStatus 是给主控统一调试打印使用的“雷达快照”。
 *
 * 这个结构体只描述最近一次解析到的 LD2451 状态，不直接改变报警逻辑。
 *
 * frame_count:
 *   已成功解析到的合法雷达上报帧总数，包含无目标空帧。
 *
 * last_rx_len:
 *   最近一次 USART1 ReceiveToIdle DMA 事件收到的字节数。
 *
 * target_count:
 *   最近一帧 payload[0] 上报的目标数量。
 *
 * alarm:
 *   最近一帧 payload[1] 的 alarm 状态。true 表示 LD2451 模块内部判断存在靠近目标。
 *
 * target_valid:
 *   true 表示最近一帧里至少有一个目标数据；false 可能是无目标空帧或 payload 不完整。
 *
 * distance_m / speed_dir / speed_kmh / snr:
 *   最近一帧中用于展示的目标参数。
 *   如果一帧里有多个目标，本模块记录距离最近的目标，方便串口观察风险目标。
 *
 * near_approach / fast_approach:
 *   最近一帧解析出的两级风险判断结果。
 *
 * approach_active / fast_approach_active:
 *   经过确认帧数和保持时间后的对外报警状态。
 *
 * approach_confirm_count / fast_confirm_count:
 *   当前连续确认帧计数，便于观察是否卡在确认阶段。
 */
typedef struct {
  uint32_t frame_count;
  uint16_t last_rx_len;
  uint8_t target_count;
  bool alarm;
  bool target_valid;
  uint8_t distance_m;
  uint8_t speed_dir;
  uint8_t speed_kmh;
  uint8_t snr;
  bool near_approach;
  bool fast_approach;
  bool approach_active;
  bool fast_approach_active;
  uint8_t approach_confirm_count;
  uint8_t fast_confirm_count;
} RadarDebugStatus;

/*
 * LD2451 雷达服务层。
 *
 * 当前工程约定：
 *   USART1 PA9/PA10  -> 连接雷达串口
 *   USART2 PA2/PA3   -> 保留给调试打印
 *
 * 本模块只负责判断“后方目标是否正在靠近”，不直接驱动蜂鸣器或灯条。
 * 后方靠近后的语音提示和 WS2812 双闪由 helmet_app.c 统一处理。
 */

/*
 * 初始化雷达服务。
 *
 * huart:
 *   连接 LD2451 的 UART 句柄。
 *
 * 内部会完成：
 *   - 保存 UART 句柄。
 *   - 初始化报警状态。
 *   - 配置 LD2451 参数。
 *   - 启动 ReceiveToIdle DMA 接收。
 */
void RadarService_Init(UART_HandleTypeDef *huart);

/*
 * 雷达服务主任务。
 *
 * 调用位置：
 *   while(1) 中周期调用。
 *
 * 内部会处理：
 *   - DMA 接收事件。
 *   - 雷达帧解析。
 *   - 靠近连续帧确认。
 */
void RadarService_Task(void);

/* 由 HAL_UARTEx_RxEventCallback() 分发调用，记录本次雷达 DMA 接收长度。 */
void RadarService_OnRxEvent(UART_HandleTypeDef *huart, uint16_t size);

/* 由 HAL_UART_ErrorCallback() 分发调用，用于恢复雷达 DMA 接收。 */
void RadarService_OnUartError(UART_HandleTypeDef *huart);

/*
 * 查询当前是否正在报警。
 *
 * 返回 true:
 *   已经连续多帧确认后方目标靠近，并且报警保持窗口未结束。
 */
bool RadarService_IsApproachActive(void);

/*
 * 查询远距离快速靠近报警状态。
 *
 * 返回 true 表示：
 *   雷达最近连续多帧检测到 10m~50m 范围内有目标高速靠近。
 *
 * 这个接口只描述“远距离快速靠近”一级风险，当前主要用于让 helmet_app.c
 * 发送 0x6A 给语音助手，播报“后方车速快请注意”。
 */
bool RadarService_IsFastApproachActive(void);

/*
 * 获取成功解析到的合法雷达上报帧数量。
 *
 * 注意：
 *   该计数包含“无目标空帧”。
 *   LD2451 手册说明：无目标时模块仍会约 1s 输出一次帧头、长度、帧尾。
 *
 * 用途：
 *   如果该数值持续增加，说明 UART 链路、波特率、DMA 和基本帧格式是通的；
 *   如果该数值一直为 0，才优先怀疑串口、供电、波特率或模块异常。
 */
uint32_t RadarService_GetFrameCount(void);

/*
 * 获取雷达调试快照。
 *
 * status:
 *   输出参数，用于应用层统一串口打印。
 *
 * 返回 true:
 *   成功写入快照。
 *
 * 返回 false:
 *   参数为空。
 */
bool RadarService_GetDebugStatus(RadarDebugStatus *status);

#endif /* RADAR_SERVICE_H */
