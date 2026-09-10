/**
 ******************************************************************************
 * @file    imu_attitude.c
 * @author  Xun Wei
 * @brief   IMU姿态解算实现
 * @note    本文件属于module层，当前只实现已经确认测试所需的静态加速度倾角计算。
 ******************************************************************************
 */

#include "imu_attitude.h"

#include <math.h>
#include <stddef.h>

#define IMU_ATTITUDE_RAD_TO_DEG 57.2957795131f /**< 弧度转换为角度的比例系数 */

/**
 * @brief  初始化一个IMU静态倾角实例
 * @param  instance 调用者持有的运行实例，不允许为空且首次调用前应清零
 * @param  config 初始化配置单，只在调用期间读取，不允许为空
 * @retval IMU_ATTITUDE_STATUS_OK表示成功，其他值表示参数或状态错误
 */
uint8_t IMU_Attitude_Register(
    IMU_AttitudeInstance* instance,
    const IMU_Attitude_Init_Config_s* config)
{
    if ((instance == NULL) || (config == NULL))
    {
        return IMU_ATTITUDE_STATUS_NULL;
    }
    if (instance->is_initialized != 0U)
    {
        return IMU_ATTITUDE_STATUS_ALREADY_INIT;
    }
    if (((config->level_accel_z_sign != 1) && (config->level_accel_z_sign != -1)) || (config->accel_norm_min_g <= 0.0f) || (config->accel_norm_max_g <= config->accel_norm_min_g))
    {
        return IMU_ATTITUDE_STATUS_INVALID_CONFIG;
    }

    instance->config = *config;
    instance->is_initialized = 1U;
    return IMU_ATTITUDE_STATUS_OK;
}

/**
 * @brief  使用机体系加速度更新静态Roll和Pitch
 * @param  instance 已初始化的IMU静态倾角实例，不允许为空
 * @param  body_accel_g 机体系三轴加速度，单位g，顺序X/Y/Z，调用期间只读
 * @retval IMU_ATTITUDE_STATUS_OK表示角度已更新，IMU_ATTITUDE_STATUS_INVALID_ACCEL表示本次输入被拒绝
 * @note   先依据水平Z轴重力符号统一重力方向，再按ZYX欧拉角定义计算静态倾角。
 */
uint8_t IMU_Attitude_Update(
    IMU_AttitudeInstance* instance,
    const float body_accel_g[3])
{
    float aligned_accel_x = 0.0f;
    float aligned_accel_y = 0.0f;
    float aligned_accel_z = 0.0f;
    float horizontal_norm_g = 0.0f;
    float gravity_sign = 0.0f;

    if ((instance == NULL) || (body_accel_g == NULL))
    {
        return IMU_ATTITUDE_STATUS_NULL;
    }
    if (instance->is_initialized == 0U)
    {
        return IMU_ATTITUDE_STATUS_NOT_INIT;
    }

    instance->output.accel_norm_g = sqrtf(
        (body_accel_g[0] * body_accel_g[0]) + (body_accel_g[1] * body_accel_g[1]) + (body_accel_g[2] * body_accel_g[2]));

    if ((instance->output.accel_norm_g < instance->config.accel_norm_min_g) || (instance->output.accel_norm_g > instance->config.accel_norm_max_g))
    {
        instance->output.accel_valid = 0U;
        return IMU_ATTITUDE_STATUS_INVALID_ACCEL;
    }

    gravity_sign = (float)instance->config.level_accel_z_sign;
    aligned_accel_x = body_accel_g[0] * gravity_sign;
    aligned_accel_y = body_accel_g[1] * gravity_sign;
    aligned_accel_z = body_accel_g[2] * gravity_sign;
    horizontal_norm_g = sqrtf(
        (aligned_accel_y * aligned_accel_y) + (aligned_accel_z * aligned_accel_z));

    instance->output.accel_roll_deg =
        atan2f(aligned_accel_y, aligned_accel_z) * IMU_ATTITUDE_RAD_TO_DEG;
    instance->output.accel_pitch_deg =
        atan2f(-aligned_accel_x, horizontal_norm_g) * IMU_ATTITUDE_RAD_TO_DEG;
    instance->output.accel_valid = 1U;
    return IMU_ATTITUDE_STATUS_OK;
}

/**
 * @brief  获取最近一次IMU静态倾角输出
 * @param  instance 已初始化的IMU静态倾角实例，不允许为空
 * @param  output 输出结构体，由调用者持有，不允许为空
 * @retval IMU_ATTITUDE_STATUS_OK表示复制成功，其他值表示参数或状态错误
 */
uint8_t IMU_Attitude_Get_Output(
    const IMU_AttitudeInstance* instance,
    IMU_Attitude_Output_s* output)
{
    if ((instance == NULL) || (output == NULL))
    {
        return IMU_ATTITUDE_STATUS_NULL;
    }
    if (instance->is_initialized == 0U)
    {
        return IMU_ATTITUDE_STATUS_NOT_INIT;
    }

    *output = instance->output;
    return IMU_ATTITUDE_STATUS_OK;
}
