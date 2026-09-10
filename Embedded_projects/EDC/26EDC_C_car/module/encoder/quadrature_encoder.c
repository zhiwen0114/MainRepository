/**
 ******************************************************************************
 * @file    quadrature_encoder.c
 * @author  Xun Wei
 * @brief   正交编码器边沿判向模块实现
 ******************************************************************************
 */

#include "quadrature_encoder.h"

int8_t QuadratureEncoder_DecodeEdge(
    QuadratureEncoder_Channel_e channel,
    uint8_t levelA,
    uint8_t levelB)
{
    uint8_t levels_equal = ((levelA != 0U) == (levelB != 0U)) ? 1U : 0U;

    if (channel == QUADRATURE_ENCODER_CHANNEL_A) {
        return (levels_equal != 0U) ? 1 : -1;
    }
    if (channel == QUADRATURE_ENCODER_CHANNEL_B) {
        return (levels_equal != 0U) ? -1 : 1;
    }
    return 0;
}
