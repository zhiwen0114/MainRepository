#include "ball_balance_controller.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static bool IsNear(float actual, float expected, float tolerance)
{
    return fabsf(actual - expected) <= tolerance;
}

int main(void)
{
    const BallBalanceConfig_s config = {
        .kp_degrees_per_mm = 0.225f,
        .ki_degrees_per_mm_second = 0.0f,
        .integral_limit_degrees = 0.0f,
        .kd_degrees_per_mm_per_second = 0.0196875f,
        .output_limit_degrees = 25.0f,
        .position_filter_alpha = 1.0f,
        .velocity_filter_alpha = 1.0f,
        .arrival_tolerance_mm = 4.0f,
        .arrival_frames = 2U,
        .pipe_direction_sign = 1
    };
    BallBalanceController_s controller;
    BallBalanceController_s limit_controller;
    BallBalanceController_s integral_controller;
    BallBalanceOutput_s output = {0};
    const BallBalanceConfig_s integral_config = {
        .kp_degrees_per_mm = 0.0f,
        .ki_degrees_per_mm_second = 0.1125f,
        .integral_limit_degrees = 0.1f,
        .kd_degrees_per_mm_per_second = 0.0f,
        .output_limit_degrees = 25.0f,
        .position_filter_alpha = 1.0f,
        .velocity_filter_alpha = 1.0f,
        .arrival_tolerance_mm = 1.0f,
        .arrival_frames = 2U,
        .pipe_direction_sign = 1
    };
    float position_mm;

    /* 三点分段换算同时覆盖正常和反向像素坐标。 */
    assert(BallBalanceController_PixelToMm(250, 100, 200, 300,
                                           &position_mm));
    assert(IsNear(position_mm, 25.0f, 0.001f));
    assert(BallBalanceController_PixelToMm(150, 300, 200, 100,
                                           &position_mm));
    assert(IsNear(position_mm, 25.0f, 0.001f));
    assert(!BallBalanceController_PixelToMm(200, 200, 200, 200,
                                            &position_mm));

    BallBalanceController_Init(&controller, &config);
    BallBalanceController_Start(&controller);
    BallBalanceController_Update(&controller, 0.0f, 0.033f, &output);
    assert(output.stage == BALL_BALANCE_STAGE_MOVE_POSITIVE);
    assert(IsNear(output.pipe_target_angle_degrees, 11.25f, 0.001f));

    /* 大偏差时PID绝对目标必须硬限制在正负25度。 */
    BallBalanceController_Init(&limit_controller, &config);
    BallBalanceController_StartZeroHold(&limit_controller);
    BallBalanceController_Update(&limit_controller, -200.0f, 0.033f, &output);
    assert(IsNear(output.pipe_target_angle_degrees, 25.0f, 0.001f));

    /* 正端连续两帧进入4mm范围后切换为负端目标。 */
    BallBalanceController_Update(&controller, 48.0f, 0.033f, &output);
    BallBalanceController_Update(&controller, 50.0f, 0.033f, &output);
    assert(output.stage == BALL_BALANCE_STAGE_MOVE_NEGATIVE);
    assert(IsNear(output.target_position_mm, -50.0f, 0.001f));

    /* 负端稳定后完成标志锁定，但目标仍保持-50mm。 */
    BallBalanceController_Update(&controller, -48.0f, 0.033f, &output);
    BallBalanceController_Update(&controller, -50.0f, 0.033f, &output);
    assert(output.stage == BALL_BALANCE_STAGE_HOLD_NEGATIVE);
    assert(output.finished == 1U);
    assert(IsNear(output.target_position_mm, -50.0f, 0.001f));

    /* 零点调试模式始终以O点为目标，不进入正式第三题阶段切换。 */
    BallBalanceController_StartZeroHold(&controller);
    BallBalanceController_Update(&controller, 10.0f, 0.033f, &output);
    assert(output.stage == BALL_BALANCE_STAGE_HOLD_ZERO);
    assert(IsNear(output.target_position_mm, 0.0f, 0.001f));
    assert(IsNear(output.error_mm, -10.0f, 0.001f));
    assert(IsNear(output.pipe_target_angle_degrees, -2.25f, 0.001f));
    assert(output.finished == 0U);

    /* 持续误差应累积Ki，达到上限后保持；重新启动必须清空历史积分。 */
    BallBalanceController_Init(&integral_controller, &integral_config);
    BallBalanceController_StartZeroHold(&integral_controller);
    BallBalanceController_Update(&integral_controller,
                                 10.0f,
                                 1.0f,
                                 &output);
    assert(IsNear(output.pipe_target_angle_degrees, -0.1f, 0.001f));
    BallBalanceController_Update(&integral_controller,
                                 10.0f,
                                 1.0f,
                                 &output);
    assert(IsNear(output.pipe_target_angle_degrees, -0.1f, 0.001f));
    BallBalanceController_StartZeroHold(&integral_controller);
    BallBalanceController_Update(&integral_controller,
                                 0.0f,
                                 1.0f,
                                 &output);
    assert(IsNear(output.pipe_target_angle_degrees, 0.0f, 0.001f));

    puts("ball_balance_controller_test: PASS");
    return 0;
}
