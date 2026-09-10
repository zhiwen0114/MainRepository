#include "program45_balance_pid.h"

/** @brief 第四、五题摆杆允许的最大绝对电机角度。 */
#define PROGRAM45_PID_ANGLE_LIMIT_DEGREES (25.0f)

/**
 * @brief 第四、五题独立PID参数
 * @note 参数从当前第三题复制；Kd暂设为0，避免底盘启动时速度项使摆杆前降。
 */
static const BallBalanceConfig_s program45PidConfig = {
    .kp_degrees_per_mm = 5.0f * 360.0f / 6400.0f,
    .ki_degrees_per_mm_second = 3.3f * 360.0f / 6400.0f,
    .integral_limit_degrees = 120.0f * 360.0f / 6400.0f,
    .kd_degrees_per_mm_per_second = 2.6f * 360.0f / 6400.0f,
    .output_limit_degrees = PROGRAM45_PID_ANGLE_LIMIT_DEGREES,
    .position_filter_alpha = 0.75f,
    .velocity_filter_alpha = 0.25f,
    .arrival_tolerance_mm = 5.0f,
    .arrival_frames = 2U,
    .pipe_direction_sign = 1
};

const BallBalanceConfig_s *Program45BalancePid_GetConfig(void)
{
    return &program45PidConfig;
}
