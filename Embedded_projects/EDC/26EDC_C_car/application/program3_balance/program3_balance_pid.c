#include "program3_balance_pid.h"

/** @brief 第三题摆杆允许的最大绝对电机角度。 */
#define PROGRAM3_PID_ANGLE_LIMIT_DEGREES (25.0f)

/**
 * @brief 第三题独立PID参数
 * @note 后续只在本文件调整第三题，修改不会影响程序4和程序5。
 */
static const BallBalanceConfig_s program3PidConfig = {
    .kp_degrees_per_mm = 7.9f * 360.0f / 6400.0f,
    .ki_degrees_per_mm_second = 3.4f * 360.0f /
        6400.0f,
    .integral_limit_degrees = 120.0f * 360.0f / 6400.0f,
    .kd_degrees_per_mm_per_second = 2.8f * 360.0f / 6400.0f,
    .output_limit_degrees = PROGRAM3_PID_ANGLE_LIMIT_DEGREES,
    .position_filter_alpha = 0.75f,
    .velocity_filter_alpha = 0.25f,
    .arrival_tolerance_mm = 8.0f,
    .arrival_frames = 2U,
    .pipe_direction_sign = 1
};

const BallBalanceConfig_s *Program3BalancePid_GetConfig(void)
{
    return &program3PidConfig;
}
