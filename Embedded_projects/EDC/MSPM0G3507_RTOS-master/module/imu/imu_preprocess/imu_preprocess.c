/**
 ******************************************************************************
 * @file    imu_preprocess.c
 * @author  Xun Wei
 * @brief   IMU通用预处理实现
 * @note    本文件属于module层，仅实现已确认测试所需的静止零偏校准与修正。
 ******************************************************************************
 */

#include "imu_preprocess.h"

#include <math.h>

/**
 * @brief  检查机体坐标轴映射是否完整且无重复
 * @param  axis_map 机体X/Y/Z轴映射配置，不允许为空
 * @retval 1表示映射有效，0表示源轴越界、方向非法或源轴重复
 */
static uint8_t IMU_Preprocess_Is_Axis_Map_Valid(const IMU_Preprocess_Axis_Map_s axis_map[3])
{
    uint8_t body_axis = 0U;
    uint8_t used_source_axes = 0U;

    for (body_axis = 0U; body_axis < 3U; body_axis++)
    {
        uint8_t source_axis = (uint8_t)axis_map[body_axis].source_axis;
        uint8_t source_axis_bit = 0U;

        if ((source_axis >= (uint8_t)IMU_PREPROCESS_AXIS_COUNT) || ((axis_map[body_axis].sign != 1) && (axis_map[body_axis].sign != -1)))
        {
            return 0U;
        }

        source_axis_bit = (uint8_t)(1U << source_axis);
        if ((used_source_axes & source_axis_bit) != 0U)
        {
            return 0U;
        }
        used_source_axes |= source_axis_bit;
    }

    return 1U;
}

/**
 * @brief  根据配置生成机体坐标系加速度和零偏修正角速度
 * @param  instance 已初始化的IMU预处理实例，不允许为空
 * @param  accel_g 传感器坐标系三轴加速度，单位g，不允许为空
 */
static void IMU_Preprocess_Update_Body_Output(
    IMU_PreprocessInstance* instance,
    const float accel_g[3])
{
    uint8_t body_axis = 0U;

    for (body_axis = 0U; body_axis < 3U; body_axis++)
    {
        const IMU_Preprocess_Axis_Map_s* axis_map = &instance->config.body_axis_map[body_axis];
        uint8_t source_axis = (uint8_t)axis_map->source_axis;
        float sign = (float)axis_map->sign;

        instance->output.body_accel_g[body_axis] = accel_g[source_axis] * sign;
        instance->output.body_gyro_dps[body_axis] =
            instance->output.gyro_corrected_dps[source_axis] * sign;
    }
}

/**
 * @brief 清空尚未完成的静止校准累计
 * @param instance 已初始化的IMU预处理实例，不允许为空
 * @note  检测到运动时必须同时清空三轴累计，保证零偏来自一个连续静止窗口。
 */
static void IMU_Preprocess_Reset_Calibration_Window(IMU_PreprocessInstance* instance)
{
    uint8_t i = 0U;

    instance->output.accepted_sample_count = 0U;
    for (i = 0U; i < 3U; i++)
    {
        instance->calibration_sum_dps[i] = 0.0f;
    }
}

/**
 * @brief  初始化一个IMU预处理实例
 * @param  instance 调用者持有的运行实例，不允许为空且首次调用前应清零
 * @param  config 初始化配置单，只在调用期间读取，不允许为空
 * @retval IMU_PREPROCESS_STATUS_OK表示成功，其他值表示参数或状态错误
 */
uint8_t IMU_Preprocess_Register(
    IMU_PreprocessInstance* instance,
    const IMU_Preprocess_Init_Config_s* config)
{
    if ((instance == NULL) || (config == NULL))
    {
        return IMU_PREPROCESS_STATUS_NULL;
    }

    if (instance->is_initialized != 0U)
    {
        return IMU_PREPROCESS_STATUS_ALREADY_INIT;
    }

    if ((config->warmup_sample_count == 0U) || (config->calibration_sample_count == 0U) || (config->verification_sample_count == 0U) || (config->accel_norm_min_g <= 0.0f) || (config->accel_norm_max_g <= config->accel_norm_min_g) || (config->gyro_norm_max_dps <= 0.0f) || (IMU_Preprocess_Is_Axis_Map_Valid(config->body_axis_map) == 0U))
    {
        return IMU_PREPROCESS_STATUS_INVALID_CONFIG;
    }

    instance->config = *config;
    instance->output.calibration_state = IMU_PREPROCESS_CALIBRATION_WARMUP;
    instance->is_initialized = 1U;
    return IMU_PREPROCESS_STATUS_OK;
}

/**
 * @brief  更新一次IMU静止零偏校准与角速度修正
 * @param  instance 已初始化的IMU预处理实例，不允许为空
 * @param  accel_g 三轴加速度输入，单位g，顺序X/Y/Z，调用期间只读
 * @param  gyro_dps 三轴角速度输入，单位deg/s，顺序X/Y/Z，调用期间只读
 * @retval IMU_PREPROCESS_STATUS_OK表示本次更新完成，其他值表示参数或状态错误
 */
uint8_t IMU_Preprocess_Update(
    IMU_PreprocessInstance* instance,
    const float accel_g[3],
    const float gyro_dps[3])
{
    uint8_t i = 0U;

    if ((instance == NULL) || (accel_g == NULL) || (gyro_dps == NULL))
    {
        return IMU_PREPROCESS_STATUS_NULL;
    }
    if (instance->is_initialized == 0U)
    {
        return IMU_PREPROCESS_STATUS_NOT_INIT;
    }

    instance->output.accel_norm_g = sqrtf(
        (accel_g[0] * accel_g[0]) + (accel_g[1] * accel_g[1]) + (accel_g[2] * accel_g[2]));
    instance->output.gyro_norm_dps = sqrtf(
        (gyro_dps[0] * gyro_dps[0]) + (gyro_dps[1] * gyro_dps[1]) + (gyro_dps[2] * gyro_dps[2]));
    instance->output.is_stationary =
        ((instance->output.accel_norm_g >= instance->config.accel_norm_min_g) && (instance->output.accel_norm_g <= instance->config.accel_norm_max_g) && (instance->output.gyro_norm_dps < instance->config.gyro_norm_max_dps)) ? 1U : 0U;

    for (i = 0U; i < 3U; i++)
    {
        instance->output.gyro_corrected_dps[i] =
            gyro_dps[i] - instance->output.gyro_bias_dps[i];
    }
    IMU_Preprocess_Update_Body_Output(instance, accel_g);

    if (instance->output.calibration_state == IMU_PREPROCESS_CALIBRATION_WARMUP)
    {
        instance->warmup_sample_count++;
        instance->output.discarded_sample_count++;
        if (instance->warmup_sample_count >= instance->config.warmup_sample_count)
        {
            instance->output.calibration_state = IMU_PREPROCESS_CALIBRATION_COLLECTING;
        }
        return IMU_PREPROCESS_STATUS_OK;
    }

    if (instance->output.calibration_state == IMU_PREPROCESS_CALIBRATION_COLLECTING)
    {
        if (instance->output.is_stationary == 0U)
        {
            instance->output.discarded_sample_count++;
            if (instance->output.accepted_sample_count > 0U)
            {
                instance->output.restart_count++;
                IMU_Preprocess_Reset_Calibration_Window(instance);
            }
            return IMU_PREPROCESS_STATUS_OK;
        }

        for (i = 0U; i < 3U; i++)
        {
            instance->calibration_sum_dps[i] += gyro_dps[i];
        }
        instance->output.accepted_sample_count++;

        if (instance->output.accepted_sample_count >= instance->config.calibration_sample_count)
        {
            for (i = 0U; i < 3U; i++)
            {
                instance->output.gyro_bias_dps[i] =
                    instance->calibration_sum_dps[i] / (float)instance->config.calibration_sample_count;
                instance->output.gyro_corrected_dps[i] =
                    gyro_dps[i] - instance->output.gyro_bias_dps[i];
            }
            IMU_Preprocess_Update_Body_Output(instance, accel_g);
            instance->output.calibration_complete = 1U;
            instance->output.calibration_state = IMU_PREPROCESS_CALIBRATION_COMPLETE;
        }

        return IMU_PREPROCESS_STATUS_OK;
    }

    if ((instance->output.verification_complete == 0U) && (instance->output.is_stationary != 0U))
    {
        for (i = 0U; i < 3U; i++)
        {
            instance->verification_sum_dps[i] += instance->output.gyro_corrected_dps[i];
        }
        instance->output.verification_sample_count++;

        if (instance->output.verification_sample_count >= instance->config.verification_sample_count)
        {
            for (i = 0U; i < 3U; i++)
            {
                instance->output.corrected_mean_dps[i] =
                    instance->verification_sum_dps[i] / (float)instance->config.verification_sample_count;
            }
            instance->output.verification_complete = 1U;
        }
    }

    return IMU_PREPROCESS_STATUS_OK;
}

/**
 * @brief  获取最近一次IMU预处理输出
 * @param  instance 已初始化的IMU预处理实例，不允许为空
 * @param  output 输出结构体，由调用者持有，不允许为空
 * @retval IMU_PREPROCESS_STATUS_OK表示复制成功，其他值表示参数或状态错误
 */
uint8_t IMU_Preprocess_Get_Output(
    const IMU_PreprocessInstance* instance,
    IMU_Preprocess_Output_s* output)
{
    if ((instance == NULL) || (output == NULL))
    {
        return IMU_PREPROCESS_STATUS_NULL;
    }
    if (instance->is_initialized == 0U)
    {
        return IMU_PREPROCESS_STATUS_NOT_INIT;
    }

    *output = instance->output;
    return IMU_PREPROCESS_STATUS_OK;
}
