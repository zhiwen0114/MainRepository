/**
 ******************************************************************************
 * @file    imu_preprocess.h
 * @author  Xun Wei
 * @brief   IMU通用预处理结构体与接口声明
 * @note    本文件属于module层，当前实现静止陀螺仪零偏校准，不依赖具体传感器或BSP。
 *          输入加速度单位为g，输入角速度单位为deg/s，应按固定周期连续调用。
 ******************************************************************************
 */

#ifndef IMU_PREPROCESS_H
#define IMU_PREPROCESS_H

#include <stdint.h>

/**
 * @brief IMU预处理返回状态
 */
typedef enum
{
    IMU_PREPROCESS_STATUS_OK = 0U,             /**< 操作成功 */
    IMU_PREPROCESS_STATUS_NULL = 1U,           /**< 实例、配置、输入或输出指针为空 */
    IMU_PREPROCESS_STATUS_INVALID_CONFIG = 2U, /**< 样本数或静止判断阈值非法 */
    IMU_PREPROCESS_STATUS_NOT_INIT = 3U,       /**< 实例尚未初始化 */
    IMU_PREPROCESS_STATUS_ALREADY_INIT = 4U    /**< 同一运行实例被重复初始化 */
} IMU_Preprocess_Status_e;

/**
 * @brief IMU静止零偏校准状态
 */
typedef enum
{
    IMU_PREPROCESS_CALIBRATION_WARMUP = 0U,     /**< 丢弃传感器启动后的前若干样本 */
    IMU_PREPROCESS_CALIBRATION_COLLECTING = 1U, /**< 连续收集满足静止条件的校准样本 */
    IMU_PREPROCESS_CALIBRATION_COMPLETE = 2U    /**< 零偏已计算并用于修正角速度 */
} IMU_Preprocess_Calibration_State_e;

/**
 * @brief IMU传感器坐标轴编号
 */
typedef enum
{
    IMU_PREPROCESS_AXIS_X = 0U,    /**< 传感器X轴 */
    IMU_PREPROCESS_AXIS_Y = 1U,    /**< 传感器Y轴 */
    IMU_PREPROCESS_AXIS_Z = 2U,    /**< 传感器Z轴 */
    IMU_PREPROCESS_AXIS_COUNT = 3U /**< 三轴总数，仅用于参数范围检查 */
} IMU_Preprocess_Axis_e;

/**
 * @brief 单个机体轴对应的传感器轴映射配置
 */
typedef struct
{
    IMU_Preprocess_Axis_e source_axis; /**< 该机体轴使用的传感器源轴 */
    int8_t sign;                       /**< 方向系数，只允许1或-1 */
} IMU_Preprocess_Axis_Map_s;

/**
 * @brief IMU预处理初始化配置单
 */
typedef struct
{
    uint32_t warmup_sample_count;               /**< 校准前无条件丢弃的样本数，必须大于0 */
    uint32_t calibration_sample_count;          /**< 连续静止校准样本数，必须大于0 */
    uint32_t verification_sample_count;         /**< 校准后静止均值验证样本数，必须大于0 */
    float accel_norm_min_g;                     /**< 静止加速度模长下限，单位g，必须大于0 */
    float accel_norm_max_g;                     /**< 静止加速度模长上限，单位g，必须大于下限 */
    float gyro_norm_max_dps;                    /**< 静止角速度模长上限，单位deg/s，必须大于0 */
    IMU_Preprocess_Axis_Map_s body_axis_map[3]; /**< 机体X/Y/Z轴的传感器源轴及方向，三个源轴不得重复 */
} IMU_Preprocess_Init_Config_s;

/**
 * @brief IMU预处理输出
 */
typedef struct
{
    float gyro_bias_dps[3];                               /**< 三轴静止零偏，单位deg/s，顺序X/Y/Z */
    float gyro_corrected_dps[3];                          /**< 传感器坐标系三轴零偏修正角速度，单位deg/s，顺序X/Y/Z */
    float corrected_mean_dps[3];                          /**< 校准后验证窗口内修正角速度均值，单位deg/s */
    float body_accel_g[3];                                /**< 机体坐标系三轴加速度，单位g，顺序X/Y/Z */
    float body_gyro_dps[3];                               /**< 机体坐标系三轴零偏修正角速度，单位deg/s，顺序X/Y/Z */
    float accel_norm_g;                                   /**< 当前加速度模长，单位g */
    float gyro_norm_dps;                                  /**< 当前原始角速度模长，单位deg/s */
    uint32_t discarded_sample_count;                      /**< 预热或运动导致的累计丢弃样本数 */
    uint32_t accepted_sample_count;                       /**< 当前连续接受的静止校准样本数 */
    uint32_t restart_count;                               /**< 运动导致校准累计清零的次数 */
    uint32_t verification_sample_count;                   /**< 校准后已接受的静止验证样本数 */
    IMU_Preprocess_Calibration_State_e calibration_state; /**< 当前零偏校准状态 */
    uint8_t is_stationary;                                /**< 0表示当前样本不满足静止条件，非0表示满足 */
    uint8_t calibration_complete;                         /**< 0表示尚未得到零偏，非0表示零偏有效 */
    uint8_t verification_complete;                        /**< 0表示修正均值尚未完成，非0表示验证窗口已完成 */
} IMU_Preprocess_Output_s;

/**
 * @brief IMU预处理运行实例
 * @note  实例存储空间由调用者持有，初始化后须在全部更新结束前保持有效。
 */
typedef struct
{
    IMU_Preprocess_Init_Config_s config; /**< 初始化配置副本 */
    IMU_Preprocess_Output_s output;      /**< 最近一次预处理输出 */
    float calibration_sum_dps[3];        /**< 校准窗口三轴角速度累计值，单位deg/s */
    float verification_sum_dps[3];       /**< 校准后验证窗口三轴修正角速度累计值，单位deg/s */
    uint32_t warmup_sample_count;        /**< 已丢弃的预热样本数 */
    uint8_t is_initialized;              /**< 0表示未初始化，非0表示可以更新 */
} IMU_PreprocessInstance;

/**
 * @brief  初始化一个IMU预处理实例
 * @param  instance 调用者持有的运行实例，不允许为空且首次调用前应清零
 * @param  config 初始化配置单，只在调用期间读取，不允许为空
 * @retval IMU_PREPROCESS_STATUS_OK表示成功，其他值表示参数或状态错误
 */
uint8_t IMU_Preprocess_Register(
    IMU_PreprocessInstance* instance,
    const IMU_Preprocess_Init_Config_s* config);

/**
 * @brief  更新一次IMU静止零偏校准与角速度修正
 * @param  instance 已初始化的IMU预处理实例，不允许为空
 * @param  accel_g 三轴加速度输入，单位g，顺序X/Y/Z，调用期间只读
 * @param  gyro_dps 三轴角速度输入，单位deg/s，顺序X/Y/Z，调用期间只读
 * @retval IMU_PREPROCESS_STATUS_OK表示本次更新完成，其他值表示参数或状态错误
 * @note   校准阶段要求静止样本连续；检测到运动后会清空未完成的校准累计。
 */
uint8_t IMU_Preprocess_Update(
    IMU_PreprocessInstance* instance,
    const float accel_g[3],
    const float gyro_dps[3]);

/**
 * @brief  获取最近一次IMU预处理输出
 * @param  instance 已初始化的IMU预处理实例，不允许为空
 * @param  output 输出结构体，由调用者持有，不允许为空
 * @retval IMU_PREPROCESS_STATUS_OK表示复制成功，其他值表示参数或状态错误
 */
uint8_t IMU_Preprocess_Get_Output(
    const IMU_PreprocessInstance* instance,
    IMU_Preprocess_Output_s* output);

#endif /* IMU_PREPROCESS_H */
