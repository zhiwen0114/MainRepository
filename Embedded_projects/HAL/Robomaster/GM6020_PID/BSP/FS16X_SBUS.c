//
// Created by YZW on 2026/8/4.
//

#include "FS16X_SBUS.h"
#include "remote_uart_dma.h"

#include <string.h>

static FS16X_SBUS_Data_t s_fs16x_data;

/**
 * @brief 解包一个 11 bit SBUS 通道。
 *
 * channel 只能传入 0~15。
 */
static uint16_t FS16X_SBUS_UnpackChannel(const uint8_t *frame, uint8_t channel)
{
    const uint32_t bit_offset = (uint32_t)channel * 11U;
    const uint32_t byte_index = FS16X_SBUS_FRAME_DATA_OFFSET + (bit_offset >> 3U);
    const uint32_t shift = bit_offset & 0x07U;

    const uint32_t packed = (uint32_t)frame[byte_index] | ((uint32_t)frame[byte_index + 1U] << 8U) | ((uint32_t)frame[byte_index + 2U] << 16U);

    return (uint16_t)((packed >> shift) & 0x07FFU);
}

/**
 * @brief 将一个摇杆原始值映射为 -660.0F~+660.0F。
 *
 * 原始值先限制到实测范围，再进行浮点缩放。
 * 死区作用于映射结果，channel_raw 不会被修改。
 */
static float FS16X_SBUS_MapJoystick(uint16_t raw_value)
{
    const float negative_span = (float)FS16X_SBUS_CHANNEL_CENTER - (float)FS16X_SBUS_CHANNEL_MIN;

    const float positive_span = (float)FS16X_SBUS_CHANNEL_MAX - (float)FS16X_SBUS_CHANNEL_CENTER;

    const float deadzone = (float)FS16X_SBUS_CHANNEL_DEADZONE;

    float offset;
    float magnitude;
    float span;
    float mapped_value;

    if (raw_value < FS16X_SBUS_CHANNEL_MIN)
    {
        raw_value = FS16X_SBUS_CHANNEL_MIN;
    }
    else if (raw_value > FS16X_SBUS_CHANNEL_MAX)
    {
        raw_value = FS16X_SBUS_CHANNEL_MAX;
    }

    offset = (float)raw_value - (float)FS16X_SBUS_CHANNEL_CENTER;

    magnitude = (offset >= 0.0F) ? offset : -offset;

    if (magnitude <= deadzone)
    {
        return 0.0F;
    }

    span = (offset >= 0.0F) ? positive_span : negative_span;

    mapped_value = (magnitude - deadzone) / (span - deadzone) * FS16X_SBUS_JOYSTICK_LIMIT;

    if (mapped_value > FS16X_SBUS_JOYSTICK_LIMIT)
    {
        mapped_value = FS16X_SBUS_JOYSTICK_LIMIT;
    }

    return (offset >= 0.0F) ? mapped_value : -mapped_value;
}

/**
 * @brief 将二档拨杆映射为 0 或 2。
 */
static uint8_t FS16X_SBUS_MapTwoPosition(uint16_t raw_value)
{
    if (raw_value < FS16X_SBUS_CHANNEL_CENTER)
    {
        return FS16X_SBUS_SWITCH_POSITION_LOW;
    }

    return FS16X_SBUS_SWITCH_POSITION_HIGH;
}

/**
 * @brief 将三档拨杆映射为 0、1 或 2。
 */
static uint8_t FS16X_SBUS_MapThreePosition(uint16_t raw_value)
{
    const uint16_t low_boundary = (FS16X_SBUS_CHANNEL_MIN + FS16X_SBUS_CHANNEL_CENTER) / 2U;

    const uint16_t high_boundary = (FS16X_SBUS_CHANNEL_CENTER + FS16X_SBUS_CHANNEL_MAX) / 2U;

    if (raw_value < low_boundary)
    {
        return FS16X_SBUS_SWITCH_POSITION_LOW;
    }

    if (raw_value > high_boundary)
    {
        return FS16X_SBUS_SWITCH_POSITION_HIGH;
    }

    return FS16X_SBUS_SWITCH_POSITION_MIDDLE;
}

/**
 * @brief 检查并解包一帧 SBUS 数据。
 *
 * 只读取当前遥控器实际使用的前 10 个通道。
 * 此处保留原始 SBUS 数值，不减去中心值，也不做范围裁剪。
 */
static bool FS16X_SBUS_DecodeFrame(const uint8_t *frame, uint16_t length, FS16X_SBUS_Data_t *output)
{
    if ((frame == NULL) || (output == NULL))
    {
        return false;
    }

    /* 标准 SBUS 固定为 25 字节。 */
    if (length != FS16X_SBUS_FRAME_LENGTH)
    {
        return false;
    }

    /* 检查帧头和帧尾。 */
    if (frame[0] != FS16X_SBUS_FRAME_HEAD)
    {
        return false;
    }

    if (frame[FS16X_SBUS_FRAME_END_INDEX] != FS16X_SBUS_FRAME_END)
    {
        return false;
    }

    /*
     * frame[23]：
     * bit2 表示 frame lost；
     * bit3 表示 failsafe。
     */
    if ((frame[FS16X_SBUS_FRAME_FLAGS_INDEX] & FS16X_SBUS_INVALID_FLAGS) != 0U)
    {
        return false;
    }

    /* 解包通道 0~9，并生成前四个摇杆的浮点值。 */
    for (uint8_t channel = 0U; channel < FS16X_SBUS_USED_CHANNEL_COUNT; channel++)
    {
        const uint16_t raw_value = FS16X_SBUS_UnpackChannel(frame, channel);

        /* 原始值始终完整保留。 */
        output->channel_raw[channel] = raw_value;

        /* 前四个通道是摇杆。 */
        if (channel < FS16X_SBUS_ANALOG_CHANNEL_COUNT)
        {
            output->joystick[channel] = FS16X_SBUS_MapJoystick(raw_value);
        }
    }
    /* 通道 7、8、10 为二档拨杆。 */
    output->switch_position[0] = FS16X_SBUS_MapTwoPosition(output->channel_raw[FS16X_SBUS_CHANNEL_SWA]);

    output->switch_position[1] = FS16X_SBUS_MapTwoPosition(output->channel_raw[FS16X_SBUS_CHANNEL_SWB]);

    /* 通道 9 为三档拨杆。 */
    output->switch_position[2] = FS16X_SBUS_MapThreePosition(output->channel_raw[FS16X_SBUS_CHANNEL_SWC]);

    output->switch_position[3] = FS16X_SBUS_MapTwoPosition(output->channel_raw[FS16X_SBUS_CHANNEL_SWD]);

    output->last_flags = frame[FS16X_SBUS_FRAME_FLAGS_INDEX];

    output->last_received_length = length;

    return true;
}
/***********************************************************************************/

/**
 * @brief 处理公共 DMA 交付的一帧 SBUS 数据。
 *
 * 该函数运行在 DMA 中断上下文中，只进行快速解析和数据更新。
 */
static bool FS16X_SBUS_FrameHandler(const uint8_t *frame, uint16_t frame_length, void *context)
{
    FS16X_SBUS_Data_t *output = (FS16X_SBUS_Data_t *)context;

    if ((frame == NULL) || (output == NULL))
    {
        return false;
    }

    output->last_received_length = frame_length;

    if (!FS16X_SBUS_DecodeFrame(frame, frame_length, output))
    {
        output->invalid_frame_count++;
        return false;
    }

    output->last_update_ms = HAL_GetTick();
    output->valid_frame_count++;

    return true;
}

/**
 * @brief 启动 FS16X 使用的公共 UART DMA 接收。
 */
HAL_StatusTypeDef FS16X_SBUS_Init(UART_HandleTypeDef *huart)
{
    if ((huart == NULL) || (huart->hdmarx == NULL))
    {
        return HAL_ERROR;
    }

    if ((huart->RxState != HAL_UART_STATE_READY) || (huart->hdmarx->State != HAL_DMA_STATE_READY))
    {
        return HAL_BUSY;
    }

    memset(&s_fs16x_data, 0, sizeof(s_fs16x_data));

    return RemoteUartDma_Start(huart, FS16X_SBUS_FRAME_LENGTH, FS16X_SBUS_FrameHandler, &s_fs16x_data);
}

/**
 * @brief 读取最近一次合法的 SBUS 数据快照。
 *
 * @return true  表示已经收到合法帧且遥控器在线。
 * @return false 表示尚未收到合法帧或遥控器已离线。
 */
bool FS16X_SBUS_Read(FS16X_SBUS_Data_t *output)
{
    uint32_t saved_primask;

    if (output == NULL)
    {
        return false;
    }

    saved_primask = __get_PRIMASK();
    __disable_irq();

    memcpy(output, &s_fs16x_data, sizeof(*output));

    __set_PRIMASK(saved_primask);

    if (output->valid_frame_count == 0U)
    {
        return false;
    }

    if ((HAL_GetTick() - output->last_update_ms) > FS16X_SBUS_OFFLINE_TIMEOUT_MS)
    {
        return false;
    }

    return true;
}
