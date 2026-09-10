#include "ball_balance_controller.h"

#include <math.h>
#include <stddef.h>

/** @brief 第三题正、负目标相对O点均为50mm。 */
#define BALL_BALANCE_TARGET_MM (50.0f)

static float BallBalanceController_GetTarget(BallBalanceStage_e stage)
{
    if (stage == BALL_BALANCE_STAGE_HOLD_ZERO) {
        return 0.0f;
    }
    return (stage == BALL_BALANCE_STAGE_MOVE_POSITIVE)
               ? BALL_BALANCE_TARGET_MM
               : -BALL_BALANCE_TARGET_MM;
}

/** @brief 将积分输出限制在配置范围内，避免长时间偏差造成积分饱和。 */
static float BallBalanceController_ClampIntegralOutput(
    float integral_output,
    float output_limit)
{
    if (integral_output > output_limit) {
        return output_limit;
    }
    if (integral_output < -output_limit) {
        return -output_limit;
    }
    return integral_output;
}

bool BallBalanceController_PixelToMm(int16_t ball_pixel,
                                     int16_t minus_5cm_pixel,
                                     int16_t zero_pixel,
                                     int16_t plus_5cm_pixel,
                                     float *position_mm)
{
    int32_t positive_span = (int32_t)plus_5cm_pixel - zero_pixel;
    int32_t negative_span = (int32_t)minus_5cm_pixel - zero_pixel;
    int32_t ball_offset = (int32_t)ball_pixel - zero_pixel;

    if ((position_mm == NULL) || (positive_span == 0) ||
        (negative_span == 0) ||
        ((positive_span > 0) == (negative_span > 0))) {
        return false;
    }

    /* 先用正端方向判断球位于O点哪一侧，再使用该侧独立比例换算。 */
    if ((ball_offset == 0) ||
        ((ball_offset > 0) == (positive_span > 0))) {
        *position_mm = 50.0f * (float)ball_offset / (float)positive_span;
    } else {
        *position_mm = -50.0f * (float)ball_offset / (float)negative_span;
    }
    return true;
}

void BallBalanceController_Init(BallBalanceController_s *controller,
                                const BallBalanceConfig_s *config)
{
    if ((controller == NULL) || (config == NULL)) {
        return;
    }

    controller->config = *config;
    controller->stage = BALL_BALANCE_STAGE_IDLE;
    controller->filtered_position_mm = 0.0f;
    controller->previous_position_mm = 0.0f;
    controller->filtered_velocity_mm_per_second = 0.0f;
    controller->integral_error_mm_seconds = 0.0f;
    controller->filter_initialized = 0U;
    controller->arrival_count = 0U;
    controller->finished = 0U;
}

void BallBalanceController_Start(BallBalanceController_s *controller)
{
    if (controller == NULL) {
        return;
    }

    controller->stage = BALL_BALANCE_STAGE_MOVE_POSITIVE;
    controller->filtered_position_mm = 0.0f;
    controller->previous_position_mm = 0.0f;
    controller->filtered_velocity_mm_per_second = 0.0f;
    controller->integral_error_mm_seconds = 0.0f;
    controller->filter_initialized = 0U;
    controller->arrival_count = 0U;
    controller->finished = 0U;
}

void BallBalanceController_StartZeroHold(BallBalanceController_s *controller)
{
    if (controller == NULL) {
        return;
    }

    /* 零点保持与正式流程使用相同PD，只把目标和阶段固定在O点。 */
    controller->stage = BALL_BALANCE_STAGE_HOLD_ZERO;
    controller->filtered_position_mm = 0.0f;
    controller->previous_position_mm = 0.0f;
    controller->filtered_velocity_mm_per_second = 0.0f;
    controller->integral_error_mm_seconds = 0.0f;
    controller->filter_initialized = 0U;
    controller->arrival_count = 0U;
    controller->finished = 0U;
}

void BallBalanceController_Update(BallBalanceController_s *controller,
                                  float measured_position_mm,
                                  float sample_period_seconds,
                                  BallBalanceOutput_s *output)
{
    float target;
    float error;
    float raw_velocity = 0.0f;
    float integral_output;
    float raw_pipe_target;

    if ((controller == NULL) || (output == NULL) ||
        (controller->stage == BALL_BALANCE_STAGE_IDLE)) {
        return;
    }

    if (controller->filter_initialized == 0U) {
        controller->filtered_position_mm = measured_position_mm;
        controller->previous_position_mm = measured_position_mm;
        controller->filter_initialized = 1U;
    } else {
        controller->filtered_position_mm +=
            controller->config.position_filter_alpha *
            (measured_position_mm - controller->filtered_position_mm);
        if (sample_period_seconds > 0.0f) {
            raw_velocity = (controller->filtered_position_mm -
                            controller->previous_position_mm) /
                           sample_period_seconds;
        }
        controller->previous_position_mm = controller->filtered_position_mm;

        /* 速度由位置差分得到，单独低通后再参与Kd，避免放大像素噪声。 */
        controller->filtered_velocity_mm_per_second +=
            controller->config.velocity_filter_alpha *
            (raw_velocity -
             controller->filtered_velocity_mm_per_second);
    }

    target = BallBalanceController_GetTarget(controller->stage);
    error = target - controller->filtered_position_mm;

    /* 仅按真实帧间隔累积误差；积分输出直接限幅后再反算内部积分量。 */
    if ((sample_period_seconds > 0.0f) &&
        (controller->config.ki_degrees_per_mm_second > 0.0f)) {
        controller->integral_error_mm_seconds +=
            error * sample_period_seconds;
        integral_output =
            controller->config.ki_degrees_per_mm_second *
            controller->integral_error_mm_seconds;
        integral_output = BallBalanceController_ClampIntegralOutput(
            integral_output,
            controller->config.integral_limit_degrees);
        controller->integral_error_mm_seconds =
            integral_output /
            controller->config.ki_degrees_per_mm_second;
    } else {
        integral_output = 0.0f;
    }

    /* 连续多帧处于较严容差内才切换阶段，避免快速经过目标点时误判。 */
    if (fabsf(error) <= controller->config.arrival_tolerance_mm) {
        if (controller->arrival_count < controller->config.arrival_frames) {
            controller->arrival_count++;
        }
    } else {
        controller->arrival_count = 0U;
    }

    if (controller->arrival_count >= controller->config.arrival_frames) {
        controller->arrival_count = 0U;
        if (controller->stage == BALL_BALANCE_STAGE_MOVE_POSITIVE) {
            controller->stage = BALL_BALANCE_STAGE_MOVE_NEGATIVE;
        } else if (controller->stage == BALL_BALANCE_STAGE_MOVE_NEGATIVE) {
            controller->stage = BALL_BALANCE_STAGE_HOLD_NEGATIVE;
            controller->finished = 1U;
        }
        target = BallBalanceController_GetTarget(controller->stage);
        error = target - controller->filtered_position_mm;
        /* 目标切换时清除上一阶段积分，防止旧方向积分推动小球继续超调。 */
        controller->integral_error_mm_seconds = 0.0f;
        integral_output = 0.0f;
    }

    /* 对测量速度做负反馈；不同题目的Kd由各自独立参数文件决定。 */
    raw_pipe_target =
        (float)controller->config.pipe_direction_sign *
        (controller->config.kp_degrees_per_mm * error +
         integral_output -
         controller->config.kd_degrees_per_mm_per_second *
             controller->filtered_velocity_mm_per_second);

    output->target_position_mm = target;
    output->current_position_mm = controller->filtered_position_mm;
    output->error_mm = error;
    output->velocity_mm_per_second =
        controller->filtered_velocity_mm_per_second;
    if (raw_pipe_target > controller->config.output_limit_degrees) {
        raw_pipe_target = controller->config.output_limit_degrees;
    } else if (raw_pipe_target < -controller->config.output_limit_degrees) {
        raw_pipe_target = -controller->config.output_limit_degrees;
    }
    output->pipe_target_angle_degrees = raw_pipe_target;
    output->stage = controller->stage;
    output->finished = controller->finished;
}
