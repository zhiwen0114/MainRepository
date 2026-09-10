//
// Created by YZW on 2026/7/23.
//

#ifndef J4340_MYFIRSTTRY_VOFA__JUSTFLOAT_H
#define J4340_MYFIRSTTRY_VOFA__JUSTFLOAT_H
#include "../Core/Inc/main.h"
#include "string.h"
/*
 * 限制一次最多发送10个浮点通道。
 */
#define VOFA_JUSTFLOAT_MAX_CHANNELS 10U

/**
 * @brief 通过UART发送一帧VOFA+ JustFloat数据。
 *
 * 本函数依次发送channel_count个32位浮点数，并在末尾追加
 * JustFloat固定帧尾：00 00 80 7F。
 *
 * @param huart         用于发送数据的UART句柄。
 * @param channels      指向浮点通道数组。
 * @param channel_count 本次发送的浮点通道数量，范围1~8。
 *
 * @return HAL_OK表示串口发送成功；
 *         HAL_ERROR表示参数无效；
 *         其他值表示HAL串口发送失败或超时。
 */
HAL_StatusTypeDef VofaJustFloat_Send(
    UART_HandleTypeDef *huart,
    const float *channels,
    uint8_t channel_count);
#endif //J4340_MYFIRSTTRY_VOFA__JUSTFLOAT_H