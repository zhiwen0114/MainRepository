/**
 ******************************************************************************
 * @file    QuaternionEKF.h
 * @author  Xun Wei
 * @brief   六轴IMU四元数EKF结构体与接口声明
 * @note    本文件属于module层。输入采用机体坐标系X/Y/Z顺序，加速度单位g，
 *          角速度单位deg/s；模块内部转换为原算法要求的rad/s。
 *          六轴IMU无法提供绝对航向参考，因此Yaw只保证短时连续性。
 ******************************************************************************
 */

#ifndef QUATERNION_EKF_H
#define QUATERNION_EKF_H

#include <stdint.h>

#include "kalman_filter.h"

/**
 * @brief 四元数EKF状态码
 */
typedef enum
{
    QUATERNION_EKF_STATUS_OK = 0U,             /**< 操作成功 */
    QUATERNION_EKF_STATUS_NULL = 1U,           /**< 输入指针为空 */
    QUATERNION_EKF_STATUS_INVALID_CONFIG = 2U, /**< 配置或初始四元数无效 */
    QUATERNION_EKF_STATUS_NOT_INIT = 3U,       /**< 实例尚未初始化 */
    QUATERNION_EKF_STATUS_ALREADY_INIT = 4U,   /**< 同一实例被重复初始化 */
    QUATERNION_EKF_STATUS_INVALID_DT = 5U,     /**< 更新周期超出配置范围 */
    QUATERNION_EKF_STATUS_INVALID_ACCEL = 6U,  /**< 加速度向量无效，无法归一化 */
    QUATERNION_EKF_STATUS_FILTER_ERROR = 7U,   /**< 卡尔曼或矩阵运算失败 */
    QUATERNION_EKF_STATUS_NUMERIC_ERROR = 8U   /**< 输入或滤波结果出现非有限数 */
} QuaternionEKF_Status_e;

/**
 * @brief 四元数EKF初始化配置单
 */
typedef struct
{
    float process_noise_quaternion;  /**< 四元数过程噪声Q1，必须大于0 */
    float process_noise_gyro_bias;   /**< X/Y陀螺零偏过程噪声Q2，必须大于等于0 */
    float measurement_noise_accel;   /**< 归一化加速度观测噪声R，必须大于0 */
    float fading_factor;             /**< 零偏协方差渐消因子lambda，范围(0,1] */
    float accel_lpf_time_constant_s; /**< 加速度一阶低通时间常数，单位s；0表示不滤波 */
    int8_t level_accel_z_sign;       /**< 水平静止时机体Z轴加速度符号，只允许1或-1 */
    float stable_gyro_max_rad_s;     /**< 卡方诊断静止判据的角速度模长上限，单位rad/s */
    float stable_accel_min_g;        /**< 卡方诊断静止判据的加速度模长下限，单位g */
    float stable_accel_max_g;        /**< 卡方诊断静止判据的加速度模长上限，单位g */
    float dt_min_s;                  /**< 允许更新周期下限，单位s，必须大于0 */
    float dt_max_s;                  /**< 允许更新周期上限，单位s，必须大于下限 */
} QuaternionEKF_Init_Config_s;

/**
 * @brief 四元数EKF输出
 */
typedef struct
{
    float quaternion[4];      /**< 姿态四元数，顺序w/x/y/z */
    float gyro_bias_rad_s[3]; /**< EKF估计的X/Y/Z残余陀螺零偏，单位rad/s；Z恒为0 */
    float quaternion_norm;    /**< 四元数模长，正常更新后应接近1 */
    float roll_deg;           /**< 绕机体X轴的ZYX欧拉Roll，单位deg，范围(-180,180] */
    float pitch_deg;          /**< 绕机体Y轴的ZYX欧拉Pitch，单位deg，范围[-90,90] */
    float yaw_deg;            /**< 绕机体Z轴的ZYX欧拉Yaw，单位deg，范围(-180,180] */
    float yaw_total_deg;      /**< 跨越正负180度后连续累计的Yaw，单位deg */
    float gyro_norm_rad_s;    /**< 扣除EKF残余零偏后的角速度模长，单位rad/s */
    float accel_norm_g;       /**< 低通后加速度模长，单位g */
    float chi_square;         /**< 最近一次加速度观测的卡方统计量 */
    uint32_t update_count;    /**< 成功更新累计次数 */
    uint32_t error_count;     /**< 静止时连续未通过卡方检验的次数 */
    int8_t matrix_status;     /**< 最近一次底层矩阵状态，定义见Kalman_Filter_Status_e */
    uint8_t stable_flag;      /**< 0表示不满足静止判据，非0表示满足 */
    uint8_t converged_flag;   /**< 0表示尚未收敛，非0表示已通过卡方收敛判定 */
} QuaternionEKF_Output_s;

/**
 * @brief 六轴IMU四元数EKF运行实例
 * @note  实例存储由调用者持有，初始化后须在全部更新结束前保持有效；禁止并发更新同一实例。
 */
typedef struct
{
    QuaternionEKF_Init_Config_s config; /**< 初始化配置副本 */
    QuaternionEKF_Output_s output;      /**< 最近一次有效输出 */
    KalmanFilterInstance filter;        /**< 六状态EKF底层滤波实例 */
    float accel_lpf_g[3];               /**< 加速度一阶低通状态，单位g */
    float orientation_cosine[3];        /**< 预测重力在机体三轴上的方向诊断量，单位rad */
    float dt_s;                         /**< 当前更新周期，单位s */
    float adaptive_gain_scale;          /**< 当前观测自适应增益比例，范围0～1 */
    float last_yaw_deg;                 /**< 上一次[-180,180]范围Yaw，单位deg */
    int32_t yaw_round_count;            /**< Yaw跨越正负180度的累计圈数 */
    uint8_t is_initialized;             /**< 0表示未初始化，非0表示可以更新 */
} QuaternionEKFInstance;

/**
 * @brief 初始化一个六轴IMU四元数EKF实例
 * @param instance 调用者持有且已清零的运行实例，不允许为空
 * @param config 初始化配置，只在调用期间读取，不允许为空
 * @param initial_quaternion 初始四元数w/x/y/z，只在调用期间读取，不允许为空
 * @retval QUATERNION_EKF_STATUS_OK表示成功，其他值表示参数或状态错误
 * @note   本函数不使用动态内存；当前测试要求IMU水平静止启动，因此初值使用[1,0,0,0]。
 */
uint8_t QuaternionEKF_Register(
    QuaternionEKFInstance* instance,
    const QuaternionEKF_Init_Config_s* config,
    const float initial_quaternion[4]);

/**
 * @brief 使用一帧机体坐标系六轴数据更新四元数EKF
 * @param instance 已初始化的EKF实例，不允许为空
 * @param body_gyro_dps 机体X/Y/Z角速度，单位deg/s，只在调用期间读取
 * @param body_accel_g 机体X/Y/Z加速度，单位g，只在调用期间读取
 * @param dt_s 相邻两帧的实测时间间隔，单位s，必须位于配置范围内
 * @retval QUATERNION_EKF_STATUS_OK表示成功，其他值表示本次输入或运算失败
 * @note   应按传感器新样本到达周期调用；本接口不访问BSP，也不阻塞。
 */
uint8_t QuaternionEKF_Update(
    QuaternionEKFInstance* instance,
    const float body_gyro_dps[3],
    const float body_accel_g[3],
    float dt_s);

/**
 * @brief 获取最近一次四元数EKF输出
 * @param instance 已初始化的EKF实例，不允许为空
 * @param output 调用者持有的输出结构体，不允许为空
 * @retval QUATERNION_EKF_STATUS_OK表示复制成功，其他值表示参数或状态错误
 */
uint8_t QuaternionEKF_Get_Output(
    const QuaternionEKFInstance* instance,
    QuaternionEKF_Output_s* output);

#endif /* QUATERNION_EKF_H */
