//
// Created by YZW on 2026/7/23.
//

#include "VOFA_JustFloat.h"

HAL_StatusTypeDef VofaJustFloat_Send(
    UART_HandleTypeDef *huart,
    const float *channels,
    uint8_t channel_count) {

    /*
     * 最大数据长度：
     * 8个float × 4字节 + 4字节帧尾 = 36字节。
     */
    uint8_t packet[
        VOFA_JUSTFLOAT_MAX_CHANNELS * sizeof(float)+ 4U ];

    uint16_t float_data_length;
    uint16_t packet_length;

    /*
     * 如果发送数据超了直接退出函数防止数据被覆盖传输
     */
    if ((huart == NULL) ||
        (channels == NULL) ||
        (channel_count == 0U) ||
        (channel_count > VOFA_JUSTFLOAT_MAX_CHANNELS))
    {
        return HAL_ERROR;
    }

    float_data_length = (uint16_t)(channel_count * sizeof(float));
    //计算实际长度

    memcpy(packet, channels, float_data_length);

    /*
     * JustFloat固定帧尾：00 00 80 7F。
     * VOFA+通过它判断一组通道数据在哪里结束。
     */
    packet[float_data_length + 0U] = 0x00U;
    packet[float_data_length + 1U] = 0x00U;
    packet[float_data_length + 2U] = 0x80U;
    packet[float_data_length + 3U] = 0x7FU;

    packet_length = float_data_length + 4U;

    return HAL_UART_Transmit(
        huart,
        packet,
        packet_length,
        100U);
}