/**
 ******************************************************************************
 * @file    line_tracker.c
 * @author  Xun Wei
 * @brief   八路黑线位置解算模块实现
 * @note    本文件属于 module 层，使用逐通道黑白标定完成归一化，再通过固定位置权重
 *          计算白底黑线的强度质心。
 ******************************************************************************
 */

#include "line_tracker.h"

#include <stddef.h>
#include <string.h>

static const float line_tracker_position_weights[LINE_TRACKER_CHANNEL_COUNT] =
    {
        -3.5f, -2.5f, -1.5f, -0.5f, 0.5f, 1.5f, 2.5f, 3.5f}; /**< 通道0到7的固定左右位置权重 */

/**
 * @brief  将浮点数限制在0到1
 * @param  value 输入值
 * @retval 输入小于0时返回0，大于1时返回1，否则返回原值
 */
static float LineTracker_Clamp_Unit(float value)
{
    if (value < 0.0f)
    {
        return 0.0f;
    }
    if (value > 1.0f)
    {
        return 1.0f;
    }
    return value;
}

/**
 * @brief  移除黑线强度弱响应死区并重新映射到0到1
 * @param  line_strength 已限幅的原始黑线强度，范围0..1
 * @param  deadband 黑线强度死区，范围[0,1)
 * @retval 死区内返回0，死区以上线性映射到0..1
 */
static float LineTracker_Apply_Deadband(float line_strength, float deadband)
{
    if (line_strength <= deadband)
    {
        return 0.0f;
    }

    return (line_strength - deadband) / (1.0f - deadband);
}

/**
 * @brief  初始化八路黑线位置解算实例
 * @param  instance 调用者持有的运行实例指针，不允许为空
 * @param  config 初始化配置单，只读且仅在调用期间访问，不允许为空
 * @retval LINE_TRACKER_STATUS_OK表示初始化成功
 * @retval LINE_TRACKER_STATUS_NULL表示实例或配置指针为空
 * @retval LINE_TRACKER_STATUS_INVALID_CONFIG表示标定值、死区或丢线阈值非法
 * @note   初始化时复制配置，config在返回后可失效；任一通道必须满足white>black。
 */
uint8_t LineTracker_Init(
    LineTrackerInstance* instance,
    const LineTracker_Init_Config_s* config)
{
    uint8_t channel = 0U;

    if ((instance == NULL) || (config == NULL))
    {
        return LINE_TRACKER_STATUS_NULL;
    }

    memset(instance, 0, sizeof(*instance));
    if ((config->line_strength_deadband < 0.0f) || (config->line_strength_deadband >= 1.0f) || (config->lost_line_min_total_strength <= 0.0f) || (config->lost_line_min_total_strength > (float)LINE_TRACKER_CHANNEL_COUNT))
    {
        return LINE_TRACKER_STATUS_INVALID_CONFIG;
    }

    for (channel = 0U; channel < LINE_TRACKER_CHANNEL_COUNT; channel++)
    {
        if ((config->black_values[channel] > 4095U) || (config->white_values[channel] > 4095U) || (config->white_values[channel] <= config->black_values[channel]))
        {
            return LINE_TRACKER_STATUS_INVALID_CONFIG;
        }

        instance->black_values[channel] = config->black_values[channel];
        instance->white_values[channel] = config->white_values[channel];
    }

    instance->line_strength_deadband = config->line_strength_deadband;
    instance->lost_line_min_total_strength =
        config->lost_line_min_total_strength;
    instance->is_initialized = 1U;

    return LINE_TRACKER_STATUS_OK;
}

/**
 * @brief  根据八路灰度值计算白底黑线的位置
 * @param  instance 已初始化的运行实例指针，不允许为空
 * @param  values 八路灰度输入，按车体左侧到右侧排列，范围0..4095，仅在调用期间读取
 * @param  output 调用者持有的输出指针，不允许为空，函数返回时写入本次归一化结果
 * @retval LINE_TRACKER_STATUS_OK表示取得有效黑线位置
 * @retval LINE_TRACKER_STATUS_NULL表示实例、输入或输出指针为空
 * @retval LINE_TRACKER_STATUS_NOT_INIT表示实例尚未初始化
 * @retval LINE_TRACKER_STATUS_LOST_LINE表示总黑线强度低于阈值，position保持为0
 * @note   通道固定权重为-3.5到+3.5；输入超出黑白标定范围时先限幅到0..1，
 *         再移除配置的弱响应死区并重新映射。
 */
uint8_t LineTracker_Calculate(
    LineTrackerInstance* instance,
    const uint16_t values[LINE_TRACKER_CHANNEL_COUNT],
    LineTracker_Output_s* output)
{
    float weighted_strength = 0.0f;
    uint8_t channel = 0U;

    if ((instance == NULL) || (values == NULL) || (output == NULL))
    {
        return LINE_TRACKER_STATUS_NULL;
    }
    if (instance->is_initialized == 0U)
    {
        return LINE_TRACKER_STATUS_NOT_INIT;
    }

    memset(output, 0, sizeof(*output));
    for (channel = 0U; channel < LINE_TRACKER_CHANNEL_COUNT; channel++)
    {
        float calibration_range =
            (float)((uint32_t)instance->white_values[channel] - (uint32_t)instance->black_values[channel]);
        float white_ratio =
            ((float)values[channel] - (float)instance->black_values[channel]) / calibration_range;
        float raw_line_strength =
            1.0f - LineTracker_Clamp_Unit(white_ratio);
        float line_strength = LineTracker_Apply_Deadband(
            raw_line_strength,
            instance->line_strength_deadband);

        output->line_strength[channel] = line_strength;
        output->total_strength += line_strength;
        weighted_strength +=
            line_tracker_position_weights[channel] * line_strength;
    }

    if (output->total_strength < instance->lost_line_min_total_strength)
    {
        return LINE_TRACKER_STATUS_LOST_LINE;
    }

    output->position = weighted_strength / output->total_strength;

    return LINE_TRACKER_STATUS_OK;
}
