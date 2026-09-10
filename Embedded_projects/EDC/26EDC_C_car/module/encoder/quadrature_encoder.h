/**
 ******************************************************************************
 * @file    quadrature_encoder.h
 * @author  Xun Wei
 * @brief   正交编码器边沿判向模块接口声明
 * @note    本文件属于 module 层，只处理A/B电平与触发通道，不依赖具体MCU和引脚。
 ******************************************************************************
 */

#ifndef QUADRATURE_ENCODER_H
#define QUADRATURE_ENCODER_H

#include <stdint.h>

/**
 * @brief 触发本次边沿的正交编码器通道
 */
typedef enum
{
    QUADRATURE_ENCODER_CHANNEL_A = 0U, /**< A相触发边沿 */
    QUADRATURE_ENCODER_CHANNEL_B      /**< B相触发边沿 */
} QuadratureEncoder_Channel_e;

/**
 * @brief 根据触发通道和当前A/B电平计算计数增量
 * @param channel 触发边沿的通道
 * @param levelA A相当前电平，0表示低电平，非0表示高电平
 * @param levelB B相当前电平，0表示低电平，非0表示高电平
 * @retval +1 正方向一步
 * @retval -1 反方向一步
 * @retval 0 channel非法
 */
int8_t QuadratureEncoder_DecodeEdge(
    QuadratureEncoder_Channel_e channel,
    uint8_t levelA,
    uint8_t levelB);

#endif
