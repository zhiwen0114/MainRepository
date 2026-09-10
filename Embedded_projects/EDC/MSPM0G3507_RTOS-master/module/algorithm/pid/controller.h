/**
 ******************************************************************************
 * @file    controller.h
 * @author  Xun Wei
 * @brief   PID 控制器接口声明
 * @date    2026-04-25
 * @note    本文件属于 module 层，用于提供通用 PID 控制器。
 *          当前参照 aerial_robot2.0_oncodex 中的 controller 写法，保留完整优化策略开关。
 ******************************************************************************
 */

#ifndef CONTROLLER_H
#define CONTROLLER_H

#include <stdint.h>

/**
 * @brief PID 优化策略使能标志位枚举
 */
typedef enum
{
    PID_IMPROVE_NONE = 0x00U,                /**< 不启用优化策略 */
    PID_INTEGRAL_LIMIT = 0x01U,              /**< 积分限幅 */
    PID_DERIVATIVE_ON_MEASUREMENT = 0x02U,   /**< 微分先行 */
    PID_TRAPEZOID_INTEGRAL = 0x04U,          /**< 梯形积分 */
    PID_PROPORTIONAL_ON_MEASUREMENT = 0x08U, /**< 比例先行 */
    PID_OUTPUT_FILTER = 0x10U,               /**< 输出滤波 */
    PID_CHANGING_INTEGRATION_RATE = 0x20U,   /**< 变速积分 */
    PID_DERIVATIVE_FILTER = 0x40U,           /**< 微分滤波 */
    PID_ERROR_HANDLE = 0x80U                 /**< 错误处理 */
} PID_Improvement_e;

/**
 * @brief PID 错误类型枚举
 */
typedef enum
{
    PID_ERROR_NONE = 0x00U,         /**< 无错误 */
    PID_MOTOR_BLOCKED_ERROR = 0x01U /**< 堵转错误 */
} PID_ErrorType_e;

/**
 * @brief PID 错误处理结构体
 */
typedef struct
{
    uint64_t error_count;       /**< 错误累计计数 */
    PID_ErrorType_e error_type; /**< 当前错误类型 */
} PID_ErrorHandler_s;

/**
 * @brief PID 初始化配置单
 */
typedef struct
{
    float kp;       /**< 比例系数 */
    float ki;       /**< 积分系数 */
    float kd;       /**< 微分系数 */
    float max_out;  /**< 输出限幅 */
    float deadband; /**< 死区范围 */

    PID_Improvement_e improve; /**< 优化策略使能标志位 */
    float integral_limit;      /**< 积分限幅 */
    float coef_a;              /**< 变速积分参数 A */
    float coef_b;              /**< 变速积分参数 B */
    float output_lpf_rc;       /**< 输出滤波 RC 常数 */
    float derivative_lpf_rc;   /**< 微分滤波 RC 常数 */
} PID_Init_Config_s;

/**
 * @brief PID 运行实例
 */
typedef struct
{
    float kp;       /**< 比例系数 */
    float ki;       /**< 积分系数 */
    float kd;       /**< 微分系数 */
    float max_out;  /**< 输出限幅 */
    float deadband; /**< 死区范围 */

    PID_Improvement_e improve; /**< 优化策略使能标志位 */
    float integral_limit;      /**< 积分限幅 */
    float coef_a;              /**< 变速积分参数 A */
    float coef_b;              /**< 变速积分参数 B */
    float output_lpf_rc;       /**< 输出滤波 RC 常数 */
    float derivative_lpf_rc;   /**< 微分滤波 RC 常数 */

    float measure;      /**< 当前反馈值 */
    float last_measure; /**< 上一次反馈值 */
    float ref;          /**< 当前设定值 */
    float err;          /**< 当前误差 */
    float last_err;     /**< 上一次误差 */
    float last_iterm;   /**< 上一次积分增量 */

    float pout;  /**< 比例输出 */
    float iout;  /**< 积分输出 */
    float dout;  /**< 微分输出 */
    float iterm; /**< 当前积分增量 */

    float out;       /**< 当前总输出 */
    float last_out;  /**< 上一次总输出 */
    float last_dout; /**< 上一次微分输出 */

    float dt;                   /**< 本次计算时间间隔，单位 s */
    uint64_t last_calculate_us; /**< 上一次PID计算入口时间戳，单位us */

    PID_ErrorHandler_s error_handler; /**< 错误处理状态 */
} PIDInstance;

void PID_Init(PIDInstance* pid, PID_Init_Config_s* config);
void PID_Reset(PIDInstance* pid);
float PID_Calculate(PIDInstance* pid, float measure, float ref);

#endif
