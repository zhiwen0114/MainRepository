/**
 ******************************************************************************
 * @file    motor_calibration.c
 * @author  Xun Wei
 * @brief   双电机落地标定序列状态机实现
 ******************************************************************************
 */

#include "motor_calibration.h"

#include <stddef.h>
#include <string.h>

/** @brief 取得编码器增量绝对值，消除左右安装方向差异 */
static uint32_t MotorCalibration_AbsCount(int32_t value)
{
    return (value < 0)
               ? (uint32_t)(-(int64_t)value)
               : (uint32_t)value;
}

bool MotorCalibration_Init(
    MotorCalibration *instance,
    const MotorCalibration_Init_Config_s *config)
{
    if ((instance == NULL) || (config == NULL) ||
        (config->pwm_stages == NULL) || (config->stage_count == 0U)) {
        return false;
    }

    memset(instance, 0, sizeof(*instance));
    instance->config = *config;
    instance->initialized = 1U;
    return true;
}

void MotorCalibration_Start(MotorCalibration *instance)
{
    if ((instance == NULL) || (instance->initialized == 0U)) {
        return;
    }

    instance->stage_distance_count = 0U;
    instance->stage_ticks = 0U;
    instance->stage_index = 0U;
    instance->finished = 0U;
    instance->running = 1U;
}

bool MotorCalibration_Update(
    MotorCalibration *instance,
    int32_t leftEncoderDelta,
    int32_t rightEncoderDelta)
{
    bool distance_limit_reached;
    bool time_limit_reached;

    if ((instance == NULL) || (instance->running == 0U)) {
        return false;
    }

    instance->stage_distance_count +=
        MotorCalibration_AbsCount(leftEncoderDelta) +
        MotorCalibration_AbsCount(rightEncoderDelta);
    instance->stage_ticks++;

    /* 限制值为0时关闭对应自动条件，使落地标定可以完全由Key4控制。 */
    distance_limit_reached =
        (instance->config.stage_distance_count != 0U) &&
        (instance->stage_distance_count >=
         instance->config.stage_distance_count);
    time_limit_reached =
        (instance->config.maximum_stage_ticks != 0U) &&
        (instance->stage_ticks >= instance->config.maximum_stage_ticks);

    if (distance_limit_reached || time_limit_reached) {
        instance->stage_index++;
        instance->stage_distance_count = 0U;
        instance->stage_ticks = 0U;

        if (instance->stage_index >= instance->config.stage_count) {
            instance->running = 0U;
            instance->finished = 1U;
            return false;
        }
    }

    return true;
}

void MotorCalibration_Stop(MotorCalibration *instance)
{
    if (instance != NULL) {
        instance->running = 0U;
    }
}

void MotorCalibration_GetStatus(
    const MotorCalibration *instance,
    MotorCalibration_Status_s *status)
{
    if (status == NULL) {
        return;
    }

    memset(status, 0, sizeof(*status));
    if ((instance == NULL) || (instance->initialized == 0U)) {
        return;
    }

    status->stage_distance_count = instance->stage_distance_count;
    status->stage_count = instance->config.stage_count;
    status->running = instance->running;
    status->finished = instance->finished;
    if (instance->running != 0U) {
        status->stage_number = (uint8_t)(instance->stage_index + 1U);
        status->command_pwm =
            instance->config.pwm_stages[instance->stage_index];
    } else if (instance->finished != 0U) {
        status->stage_number = instance->config.stage_count;
    }
}
