//
// Created by YZW on 2026/7/28.
//

#include "remote_map.h"

/**
 * @brief 将 DR16 摇杆原始值转换为带死区的速度比例。
 *
 * @param channel_raw       DR16 摇杆原始值。
 * @param max_velocity_rad_s 最大输出速度，单位 rad/s。
 * @return 归一化后的速度，范围为
 *         [-max_velocity_rad_s, max_velocity_rad_s]。
 */
float JoystickToVelocity(uint16_t channel_raw, float max_velocity_rad_s)
{
    const int32_t channel_span = (int32_t)DR16_CHANNEL_RAW_MAX - (int32_t)DR16_CHANNEL_RAW_MID;

    int32_t offset = (int32_t)channel_raw - (int32_t)DR16_CHANNEL_RAW_MID;

    int32_t magnitude;
    float normalized_command;

    /* 限制输入范围，避免异常值导致输出超限。 */
    if (offset > channel_span)
    {
        offset = channel_span;
    }
    else if (offset < -channel_span)
    {
        offset = -channel_span;
    }

    magnitude = (offset >= 0) ? offset : -offset;

    /* 位于死区内时输出零。 */
    if (magnitude <= (int32_t)REMOTE_DEADZONE_RAW)
    {
        return 0.0F;
    }

    /*
     * 去除死区后重新映射剩余行程，
     * 避免刚越过死区时产生输出跳变。
     */
    normalized_command = (float)(magnitude - (int32_t)REMOTE_DEADZONE_RAW) / (float)(channel_span - (int32_t)REMOTE_DEADZONE_RAW);

    if (offset < 0)
    {
        normalized_command = -normalized_command;
    }

    return normalized_command * max_velocity_rad_s;
}
