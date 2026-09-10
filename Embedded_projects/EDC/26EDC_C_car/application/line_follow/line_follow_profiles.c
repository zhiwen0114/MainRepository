#include "line_follow_profiles.h"

/*
 * 第二题实车参数：后续调第二题时只修改本配置。
 * 四档基础速度随偏差增大而降低，PD参数和快速转向斜坡负责及时回正。
 */
static const LineFollowController_Init_Config_s question2Config = {
    .center_position = 0.0f,
    .kp = 20.0f,
    .kd = 12.0f,
    .derivative_filter_alpha = 0.35f,
    .center_kp = 10.0f,
    .center_error_limit = 0.5f,
    .fast_error_limit = 0.5f,
    .medium_error_limit = 1.5f,
    .slow_error_limit = 2.5f,
    .fast_pwm = 42.0f,
    .medium_pwm = 34.0f,
    .slow_pwm = 26.0f,
    .minimum_pwm = 22.0f,
    .maximum_pwm = 90.0f,
    .maximum_turn_pwm = 30.0f,
    .base_slew_step = 3.0f,
    .turn_slew_step = 10.0f,
};

/*
 * 第四、五题平衡底盘参数：转向部分完全复用第二题，避免低增益造成慢摆。
 * 基础速度约为第二题的2/3；慢速档和最低档保留22以上，防止电机进入无效区。
 * 0.30 PWM/10 ms使直线档平滑升至26，减小底盘纵向加速度对钢球的扰动。
 */
static const LineFollowController_Init_Config_s balanceConfig = {
    .center_position = 0.0f,
    .kp = 20.0f,
    .kd = 12.0f,
    .derivative_filter_alpha = 0.35f,
    .center_kp = 10.0f,
    .center_error_limit = 0.5f,
    .fast_error_limit = 0.5f,
    .medium_error_limit = 1.5f,
    .slow_error_limit = 2.5f,
    .fast_pwm = 29.0f,
    .medium_pwm = 27.0f,
    .slow_pwm = 25.0f,
    .minimum_pwm = 23.0f,
    .maximum_pwm = 90.0f,
    .maximum_turn_pwm = 30.0f,
    .base_slew_step = 0.30f,
    .turn_slew_step = 10.0f,
};

const LineFollowController_Init_Config_s *LineFollowProfiles_GetQuestion2(void)
{
    return &question2Config;
}

const LineFollowController_Init_Config_s *LineFollowProfiles_GetBalance(void)
{
    return &balanceConfig;
}
