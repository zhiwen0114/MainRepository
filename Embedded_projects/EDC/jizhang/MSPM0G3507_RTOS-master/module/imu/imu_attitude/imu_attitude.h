/**
 ******************************************************************************
 * @file    imu_attitude.h
 * @author  Xun Wei
 * @brief   IMU姿态解算结构体与接口声明
 * @note    本文件属于module层，当前仅实现静态加速度Roll/Pitch倾角计算。
 *          输入必须是机体坐标系加速度，单位g；Yaw不能由加速度单独确定。
 ******************************************************************************
 */

#ifndef IMU_ATTITUDE_H
#define IMU_ATTITUDE_H

#include <stdint.h>

/**
 * @brief IMU姿态解算返回状态
 */
typedef enum
{
    IMU_ATTITUDE_STATUS_OK = 0U,             /**< 操作成功 */
    IMU_ATTITUDE_STATUS_NULL = 1U,           /**< 实例、配置、输入或输出指针为空 */
    IMU_ATTITUDE_STATUS_INVALID_CONFIG = 2U, /**< 重力方向或加速度模长阈值非法 */
    IMU_ATTITUDE_STATUS_NOT_INIT = 3U,       /**< 实例尚未初始化 */
    IMU_ATTITUDE_STATUS_ALREADY_INIT = 4U,   /**< 同一运行实例被重复初始化 */
    IMU_ATTITUDE_STATUS_INVALID_ACCEL = 5U   /**< 当前加速度模长不适合静态倾角计算 */
} IMU_Attitude_Status_e;

/**
 * @brief IMU静态倾角初始化配置单
 */
typedef struct
{
    int8_t level_accel_z_sign; /**< 水平静止时机体Z轴加速度符号，只允许1或-1 */
    float accel_norm_min_g;    /**< 允许计算静态倾角的加速度模长下限，单位g，必须大于0 */
    float accel_norm_max_g;    /**< 允许计算静态倾角的加速度模长上限，单位g，必须大于下限 */
} IMU_Attitude_Init_Config_s;

/**
 * @brief IMU静态倾角输出
 */
typedef struct
{
    float accel_roll_deg;  /**< 由静态加速度计算的Roll，单位deg，范围[-180, 180] */
    float accel_pitch_deg; /**< 由静态加速度计算的Pitch，单位deg，范围[-90, 90] */
    float accel_norm_g;    /**< 当前机体系加速度模长，单位g */
    uint8_t accel_valid;   /**< 0表示本次输入无效且角度保持上次有效值，非0表示角度已更新 */
} IMU_Attitude_Output_s;

/**
 * @brief IMU静态倾角运行实例
 * @note  实例存储空间由调用者持有，初始化后须在全部更新结束前保持有效。
 */
typedef struct
{
    IMU_Attitude_Init_Config_s config; /**< 初始化配置副本 */
    IMU_Attitude_Output_s output;      /**< 最近一次静态倾角输出 */
    uint8_t is_initialized;            /**< 0表示未初始化，非0表示可以更新 */
} IMU_AttitudeInstance;

/**
 * @brief  初始化一个IMU静态倾角实例
 * @param  instance 调用者持有的运行实例，不允许为空且首次调用前应清零
 * @param  config 初始化配置单，只在调用期间读取，不允许为空
 * @retval IMU_ATTITUDE_STATUS_OK表示成功，其他值表示参数或状态错误
 */
uint8_t IMU_Attitude_Register(
    IMU_AttitudeInstance* instance,
    const IMU_Attitude_Init_Config_s* config);

/**
 * @brief  使用机体系加速度更新静态Roll和Pitch
 * @param  instance 已初始化的IMU静态倾角实例，不允许为空
 * @param  body_accel_g 机体系三轴加速度，单位g，顺序X/Y/Z，调用期间只读
 * @retval IMU_ATTITUDE_STATUS_OK表示角度已更新，IMU_ATTITUDE_STATUS_INVALID_ACCEL表示本次输入被拒绝
 * @note   本接口只适用于静止或低动态状态，不计算Yaw，也不包含陀螺仪融合。
 */
uint8_t IMU_Attitude_Update(
    IMU_AttitudeInstance* instance,
    const float body_accel_g[3]);

/**
 * @brief  获取最近一次IMU静态倾角输出
 * @param  instance 已初始化的IMU静态倾角实例，不允许为空
 * @param  output 输出结构体，由调用者持有，不允许为空
 * @retval IMU_ATTITUDE_STATUS_OK表示复制成功，其他值表示参数或状态错误
 */
uint8_t IMU_Attitude_Get_Output(
    const IMU_AttitudeInstance* instance,
    IMU_Attitude_Output_s* output);

#endif /* IMU_ATTITUDE_H */
