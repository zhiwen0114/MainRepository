#include "water_pipe_axis.h"

#include <math.h>

/** @brief 弧度转角度的固定换算系数。 */
#define WATER_PIPE_AXIS_DEGREES_PER_RADIAN (57.2957795f)

float WaterPipeAxis_PulsesToTravelMm(int32_t pulses)
{
    return (float)pulses * WATER_PIPE_AXIS_MM_PER_PULSE;
}

float WaterPipeAxis_PulsesToAngleDegrees(int32_t pulses)
{
    float travel_ratio;

    /* 当前机械限位远小于摆臂长度，因此asin输入始终处于有效范围。 */
    travel_ratio = WaterPipeAxis_PulsesToTravelMm(pulses) /
                   WATER_PIPE_AXIS_ARM_LENGTH_MM;
    return asinf(travel_ratio) * WATER_PIPE_AXIS_DEGREES_PER_RADIAN;
}

float WaterPipeAxis_MotorPulsesToAngleDegrees(int32_t pulses)
{
    /* 电机32细分下6400脉冲为一整圈360度。 */
    return (float)pulses * 360.0f /
           (float)WATER_PIPE_AXIS_MOTOR_PULSES_PER_REVOLUTION;
}

int32_t WaterPipeAxis_MotorAngleDegreesToPulses(float angle_degrees)
{
    float pulses;

    pulses = angle_degrees *
             (float)WATER_PIPE_AXIS_MOTOR_PULSES_PER_REVOLUTION /
             360.0f;
    return (pulses >= 0.0f) ? (int32_t)(pulses + 0.5f)
                           : (int32_t)(pulses - 0.5f);
}

int32_t WaterPipeAxis_EncoderCountsToPulses(int32_t encoder_counts)
{
    int64_t scaled_counts;

    /*
     * 先用64位整数完成乘法，避免累计位置较大时溢出；除法前加半个
     * 编码器一圈计数，使正数和负数都按最接近的脉冲对称取整。
     */
    scaled_counts = (int64_t)encoder_counts *
                    WATER_PIPE_AXIS_MOTOR_PULSES_PER_REVOLUTION;
    if (scaled_counts >= 0) {
        scaled_counts +=
            WATER_PIPE_AXIS_ENCODER_COUNTS_PER_REVOLUTION / 2;
    } else {
        scaled_counts -=
            WATER_PIPE_AXIS_ENCODER_COUNTS_PER_REVOLUTION / 2;
    }

    return (int32_t)(scaled_counts /
                     WATER_PIPE_AXIS_ENCODER_COUNTS_PER_REVOLUTION);
}

bool WaterPipeAxis_IsWithinHardLimit(int32_t target_pulses)
{
    return (target_pulses >= -WATER_PIPE_AXIS_HARD_LIMIT_PULSES) &&
           (target_pulses <= WATER_PIPE_AXIS_HARD_LIMIT_PULSES);
}

int32_t WaterPipeAxis_ClampControlTarget(int32_t target_pulses)
{
    if (target_pulses > WATER_PIPE_AXIS_CONTROL_LIMIT_PULSES) {
        return WATER_PIPE_AXIS_CONTROL_LIMIT_PULSES;
    }
    if (target_pulses < -WATER_PIPE_AXIS_CONTROL_LIMIT_PULSES) {
        return -WATER_PIPE_AXIS_CONTROL_LIMIT_PULSES;
    }
    return target_pulses;
}
