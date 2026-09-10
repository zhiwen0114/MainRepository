/**
 ******************************************************************************
 * @file    motor_calibration.h
 * @author  Xun Wei
 * @brief   双电机落地标定序列状态机接口声明
 * @note    本模块只根据编码器增量切换PWM档位，不访问电机或具体MCU。
 ******************************************************************************
 */

#ifndef MOTOR_CALIBRATION_H
#define MOTOR_CALIBRATION_H

#include <stdbool.h>
#include <stdint.h>

/** @brief 标定序列初始化配置 */
typedef struct
{
    const uint8_t *pwm_stages;     /**< 依次执行的PWM档位数组 */
    uint8_t stage_count;           /**< PWM档位总数 */
    uint32_t stage_distance_count; /**< 每档计数和上限，0表示不按距离自动结束 */
    uint16_t maximum_stage_ticks;  /**< 每档周期上限，0表示不按时间自动结束 */
} MotorCalibration_Init_Config_s;

/** @brief 标定序列运行实例 */
typedef struct
{
    MotorCalibration_Init_Config_s config; /**< 初始化配置的内部副本 */
    uint32_t stage_distance_count;          /**< 当前档位累计编码器计数和 */
    uint16_t stage_ticks;                   /**< 当前档位已经运行的10 ms周期数 */
    uint8_t stage_index;                    /**< 当前档位下标，从0开始 */
    uint8_t initialized;                    /**< 非0表示配置有效 */
    uint8_t running;                        /**< 非0表示标定正在运行 */
    uint8_t finished;                       /**< 非0表示所有档位已完成 */
} MotorCalibration;

/** @brief 标定序列对外状态 */
typedef struct
{
    uint32_t stage_distance_count; /**< 当前档位累计编码器计数和 */
    uint8_t stage_number;          /**< 当前档位编号，从1开始；未启动时为0 */
    uint8_t stage_count;           /**< 档位总数 */
    uint8_t command_pwm;           /**< 当前应写入双电机的PWM，结束后为0 */
    uint8_t running;               /**< 非0表示正在运行 */
    uint8_t finished;              /**< 非0表示自动完成 */
} MotorCalibration_Status_s;

/**
 * @brief 初始化电机标定序列
 * @param instance 调用者持有的实例，不允许为空
 * @param config 标定配置，不允许为空
 * @retval true 初始化成功
 * @retval false 指针为空或配置无有效档位
 */
bool MotorCalibration_Init(
    MotorCalibration *instance,
    const MotorCalibration_Init_Config_s *config);

/** @brief 从第一档开始一次新的标定序列 */
void MotorCalibration_Start(MotorCalibration *instance);

/**
 * @brief 用本周期编码器增量推进标定序列
 * @param instance 已初始化的实例
 * @param leftEncoderDelta 左轮本周期编码器增量
 * @param rightEncoderDelta 右轮本周期编码器增量
 * @retval true 标定仍在运行
 * @retval false 未运行或已经完成
 */
bool MotorCalibration_Update(
    MotorCalibration *instance,
    int32_t leftEncoderDelta,
    int32_t rightEncoderDelta);

/** @brief 人工停止当前标定序列 */
void MotorCalibration_Stop(MotorCalibration *instance);

/** @brief 读取当前档位、PWM和距离状态 */
void MotorCalibration_GetStatus(
    const MotorCalibration *instance,
    MotorCalibration_Status_s *status);

#endif
