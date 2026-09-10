/**
 ******************************************************************************
 * @file    line_follow_controller.c
 * @author  Xun Wei
 * @brief   循迹滤波PD控制器实现
 ******************************************************************************
 */

#include "line_follow_controller.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/**
 * @brief 将数值限制到指定范围
 * @param value 输入值
 * @param minimum 最小允许值
 * @param maximum 最大允许值
 * @return 限幅后的数值
 */
static float LineFollowController_Clamp(
    float value,
    float minimum,
    float maximum)
{
    if (value < minimum) {
        return minimum;
    }
    if (value > maximum) {
        return maximum;
    }
    return value;
}

/**
 * @brief 按最大变化量使当前PWM靠近目标PWM
 * @param current 当前PWM
 * @param target 目标PWM
 * @param step 本周期允许的最大变化量
 * @return 本周期的新PWM
 * @note 斜坡用于减小小车加减速和转弯突变对滚球的扰动。
 */
static float LineFollowController_Move_Towards(
    float current,
    float target,
    float step)
{
    if (target > (current + step)) {
        return current + step;
    }
    if (target < (current - step)) {
        return current - step;
    }
    return target;
}

/**
 * @brief 根据位置误差选择基础PWM
 * @param config 控制器配置，不允许为空
 * @param absoluteError 位置误差绝对值
 * @return 当前误差档位对应的基础PWM
 */
static float LineFollowController_Select_Base(
    const LineFollowController_Init_Config_s *config,
    float absoluteError)
{
    if (absoluteError <= config->fast_error_limit) {
        return config->fast_pwm;
    }
    if (absoluteError <= config->medium_error_limit) {
        return config->medium_pwm;
    }
    if (absoluteError <= config->slow_error_limit) {
        return config->slow_pwm;
    }
    return config->minimum_pwm;
}

bool LineFollowController_Init(
    LineFollowController *instance,
    const LineFollowController_Init_Config_s *config)
{
    if ((instance == NULL) || (config == NULL)) {
        return false;
    }

    memset(instance, 0, sizeof(*instance));
    instance->config = *config;
    instance->base_pwm_limit = config->maximum_pwm;
    instance->base_pwm_slew_step = config->base_slew_step;
    instance->base_pwm_target_ceiling = config->maximum_pwm;
    instance->turn_pwm_slew_step = config->turn_slew_step;
    instance->initialized = 1U;
    return true;
}

void LineFollowController_Reset(LineFollowController *instance)
{
    if (instance == NULL) {
        return;
    }

    instance->last_base_pwm = 0.0f;
    instance->last_turn_pwm = 0.0f;
    instance->last_error = 0.0f;
    instance->filtered_error_delta = 0.0f;
    instance->error_initialized = 0U;

    /*
     * 终点阶段若短暂丢线，允许从0按当前里程上限重新起步；
     * 正常模式则恢复为配置允许的最大目标，不附加单调约束。
     */
    instance->base_pwm_target_ceiling =
        (instance->base_pwm_decrease_only != 0U)
            ? instance->base_pwm_limit
            : instance->config.maximum_pwm;
}

void LineFollowController_SetApproachLimits(
    LineFollowController *instance,
    float maximumBasePwm,
    float basePwmSlewStep,
    float maximumTurnBaseRatio,
    float turnPwmSlewStep)
{
    if ((instance == NULL) || (instance->initialized == 0U)) {
        return;
    }

    /* 首次进入终点阶段时，从当前实际基础PWM开始禁止再次提速。 */
    if (instance->base_pwm_decrease_only == 0U) {
        instance->base_pwm_target_ceiling = instance->last_base_pwm;
        instance->base_pwm_decrease_only = 1U;
    }
    instance->base_pwm_limit = LineFollowController_Clamp(
        maximumBasePwm,
        0.0f,
        instance->config.maximum_pwm);
    instance->base_pwm_slew_step = basePwmSlewStep;
    instance->turn_pwm_base_ratio = maximumTurnBaseRatio;
    instance->turn_pwm_slew_step = turnPwmSlewStep;
}

void LineFollowController_ClearApproachLimits(LineFollowController *instance)
{
    if ((instance == NULL) || (instance->initialized == 0U)) {
        return;
    }

    instance->base_pwm_limit = instance->config.maximum_pwm;
    instance->base_pwm_slew_step = instance->config.base_slew_step;
    instance->base_pwm_target_ceiling = instance->config.maximum_pwm;
    instance->turn_pwm_base_ratio = 0.0f;
    instance->turn_pwm_slew_step = instance->config.turn_slew_step;
    instance->base_pwm_decrease_only = 0U;
}

bool LineFollowController_Update(
    LineFollowController *instance,
    float position,
    uint8_t lineValid,
    LineFollowController_Output_s *output)
{
    float absolute_error;
    float derivative_pwm;
    float desired_base_pwm;
    float desired_left_pwm;
    float desired_right_pwm;
    float desired_turn_pwm;
    float error_delta;
    float maximum_turn_pwm;
    float steering_kp;

    if ((instance == NULL) || (output == NULL) ||
        (instance->initialized == 0U)) {
        return false;
    }

    memset(output, 0, sizeof(*output));
    if (lineValid == 0U) {
        /* 丢线或图案不可信时不做平滑减速，直接清零以保证安全。 */
        LineFollowController_Reset(instance);
        return true;
    }

    output->error = position - instance->config.center_position;
    absolute_error = fabsf(output->error);
    desired_base_pwm = LineFollowController_Select_Base(
        &instance->config,
        absolute_error);
    desired_base_pwm = fminf(desired_base_pwm, instance->base_pwm_limit);

    /*
     * 终点阶段锁存出现过的最低基础目标。弯道降速后即使重新回正，
     * 也不会在刹车前再次提高纵向速度；该限制不作用于转向PWM。
     */
    if (instance->base_pwm_decrease_only != 0U) {
        desired_base_pwm = fminf(
            desired_base_pwm,
            instance->base_pwm_target_ceiling);
        instance->base_pwm_target_ceiling = desired_base_pwm;
    }

    /* 中心两侧探头易在±0.5间切换，局部降低增益可减小直线蛇形摆动。 */
    steering_kp = (absolute_error <= instance->config.center_error_limit)
                      ? instance->config.center_kp
                      : instance->config.kp;

    /* 首个有效样本只建立历史，避免启动时把初始误差当作瞬时跳变。 */
    if (instance->error_initialized == 0U) {
        instance->last_error = output->error;
        instance->filtered_error_delta = 0.0f;
        instance->error_initialized = 1U;
    } else {
        error_delta = output->error - instance->last_error;
        instance->last_error = output->error;
        instance->filtered_error_delta +=
            instance->config.derivative_filter_alpha *
            (error_delta - instance->filtered_error_delta);
    }
    derivative_pwm = instance->config.kd *
                     instance->filtered_error_delta;

    /* 先更新本周期实际基础PWM，终点动态转向上限以该值为准。 */
    if ((instance->last_base_pwm == 0.0f) &&
        (desired_base_pwm > 0.0f)) {
        /*
         * 电机存在静止死区，直接从0按普通斜坡爬升会在多个周期内
         * 只有几单位PWM，表现为摆杆已动作但底盘完全不起步。
         * 首个有效线路样本直接输出当前档位目标，后续仍使用原斜坡
         * 控制加速度；程序4/5中点起步因此直接进入30 PWM有效区。
         */
        instance->last_base_pwm = desired_base_pwm;
    } else {
        instance->last_base_pwm = LineFollowController_Move_Towards(
            instance->last_base_pwm,
            desired_base_pwm,
            instance->base_pwm_slew_step);
    }

    maximum_turn_pwm = instance->config.maximum_turn_pwm;
    if (instance->base_pwm_decrease_only != 0U) {
        maximum_turn_pwm = fminf(
            maximum_turn_pwm,
            instance->last_base_pwm * instance->turn_pwm_base_ratio);
    }

    /* 正常阶段保留原转向能力，终点阶段随基础速度同比收窄转向差速。 */
    desired_turn_pwm = LineFollowController_Clamp(
        steering_kp * output->error + derivative_pwm,
        -maximum_turn_pwm,
        maximum_turn_pwm);
    instance->last_turn_pwm = LineFollowController_Move_Towards(
        instance->last_turn_pwm,
        desired_turn_pwm,
        instance->turn_pwm_slew_step);

    /* 基础速度下降快于转向斜坡时立即收窄旧转向量，只会减小驱动力。 */
    instance->last_turn_pwm = LineFollowController_Clamp(
        instance->last_turn_pwm,
        -maximum_turn_pwm,
        maximum_turn_pwm);
    output->base_pwm = instance->last_base_pwm;
    output->turn_pwm = instance->last_turn_pwm;

    desired_left_pwm = LineFollowController_Clamp(
        output->base_pwm + output->turn_pwm,
        0.0f,
        instance->config.maximum_pwm);
    desired_right_pwm = LineFollowController_Clamp(
        output->base_pwm - output->turn_pwm,
        0.0f,
        instance->config.maximum_pwm);

    /* 最终限幅使内侧轮最低为0，正常循迹期间不允许车轮反转。 */
    output->left_pwm = desired_left_pwm;
    output->right_pwm = desired_right_pwm;
    return true;
}
