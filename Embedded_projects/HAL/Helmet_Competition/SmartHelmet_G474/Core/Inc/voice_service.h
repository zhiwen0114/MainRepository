#ifndef VOICE_SERVICE_H
#define VOICE_SERVICE_H

/*
 * 文件名：voice_service.h
 *
 * 文件定位：
 *   ASRPRO 语音助手 UART 服务层对外接口和命令字定义。
 *
 * 当前协议是单字节命令协议：
 *   MCU -> ASRPRO：触发语音播报或询问。
 *   ASRPRO -> MCU：语音识别结果通知主控。
 */

#include "stm32g4xx_hal.h"

#include <stdbool.h>
#include <stdint.h>

/*
 * ASRPRO voice assistant UART service.
 *
 * Hardware in the current G474 project:
 *   UART4 TX/RX, 9600 8N1
 *   MCU TX -> ASRPRO RX
 *   MCU RX -> ASRPRO TX
 *
 * 中文说明：
 *   本模块只处理 UART 传输和单字节命令队列。
 *   头盔业务行为仍由 helmet_app.c 决定。
 */

/* MCU -> ASRPRO commands：主控发送给语音模块的播报/询问命令。 */
#define VOICE_TO_ASR_BATTERY_PREFIX      0x1AU
#define VOICE_TO_ASR_SEPARATION_FAR      0x1DU
#define VOICE_TO_ASR_FALL_ASK            0x2AU
#define VOICE_TO_ASR_POSTURE_BAD         0x3AU
#define VOICE_TO_ASR_REAR_APPROACH       0x4AU
#define VOICE_TO_ASR_REAR_FAST_APPROACH  0x6AU

/* ASRPRO -> MCU commands：语音模块识别到用户语音后发给主控的命令。 */
#define VOICE_FROM_ASR_BATTERY_QUERY     0x1BU
#define VOICE_FROM_ASR_SOS_NEED_HELP     0x2BU
#define VOICE_FROM_ASR_SOS_CANCEL        0x2CU
#define VOICE_FROM_ASR_LEFT_TURN         0x3BU
#define VOICE_FROM_ASR_RIGHT_TURN        0x4BU
#define VOICE_FROM_ASR_HAZARD_ON         0x5BU
#define VOICE_FROM_ASR_LEFT_TURN_OFF     0x6BU
#define VOICE_FROM_ASR_RIGHT_TURN_OFF    0x7BU
#define VOICE_FROM_ASR_HAZARD_OFF        0x8BU

/*
 * 初始化语音服务。
 *
 * huart:
 *   连接 ASRPRO 的 UART 句柄，当前通常是 &huart4。
 */
void VoiceService_Init(UART_HandleTypeDef *huart);

/*
 * 语音服务主任务。
 *
 * 处理 UART ReceiveToIdle DMA 收到的字节，并把有效命令放入环形队列。
 */
void VoiceService_Task(void);

/*
 * 使用 DMA 向 ASRPRO 发送一个单字节命令。
 *
 * 返回 true 表示 DMA 已启动。
 * 返回 false 表示串口未初始化或上一字节还没发完。
 */
bool VoiceService_SendCommandDma(uint8_t cmd);

/*
 * 使用 DMA 向 ASRPRO 发送一段短命令。
 *
 * data:
 *   待发送字节数组。
 *
 * len:
 *   待发送字节数。当前主要用于 2 字节电量协议：
 *     0x1A, 0xXX
 *   其中 0xXX 是 0~99 的百分制电量。
 *
 * 返回 true:
 *   DMA 已启动。
 *
 * 返回 false:
 *   串口未初始化、参数无效、上一帧还没发完或 HAL 启动失败。
 */
bool VoiceService_SendBytesDma(const uint8_t *data, uint16_t len);

/*
 * 从语音命令队列读取一条命令。
 *
 * cmd:
 *   输出参数，读取成功时写入命令字节。
 *
 * 返回 true:
 *   成功读到一条命令。
 *
 * 返回 false:
 *   队列为空或参数为空。
 */
bool VoiceService_ReadCommand(uint8_t *cmd);

/* 由 HAL_UARTEx_RxEventCallback() 分发调用。 */
void VoiceService_OnRxEvent(UART_HandleTypeDef *huart, uint16_t size);

/* 由 HAL_UART_TxCpltCallback() 分发调用，用于清除发送 busy 状态。 */
void VoiceService_OnTxComplete(UART_HandleTypeDef *huart);

/* 由 HAL_UART_ErrorCallback() 分发调用，用于恢复 UART4 DMA 接收。 */
void VoiceService_OnUartError(UART_HandleTypeDef *huart);

#endif /* VOICE_SERVICE_H */
