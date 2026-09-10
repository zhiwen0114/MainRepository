/**
 ******************************************************************************
 * @file    robot_chassis_yaw_rate_test.h
 * @author  Xun Wei
 * @brief   差速底盘Yaw角度与角速度串级闭环调试期测试入口声明
 * @note    本文件属于 application 层，用于验证相对Yaw角度外环和已通过的角速度内环。
 *          测试完成后应删除本文件及初始化、任务调用入口。
 ******************************************************************************
 */

#ifndef ROBOT_CHASSIS_YAW_RATE_TEST_H
#define ROBOT_CHASSIS_YAW_RATE_TEST_H

#include <stdint.h>

#include "msp_motor_driver.h"
#include "robot_def.h"

/**
 * @brief 差速底盘Yaw角度与角速度串级闭环调试期测试状态
 * @note  调试期结构体：只用于观察相对角度目标、两级PID和差速电机输出。
 */
typedef struct
{
    INS_Output_s ins_output;                           /**< 调试期成员：最近一次成功读取的INS输出 */
    int16_t motor_speed[MSP_MOTOR_DRIVER_MOTOR_COUNT]; /**< 调试期成员：最近一次四路电机命令，当前范围-30..30 */
    uint64_t last_ins_message_us;                      /**< 调试期成员：最近一次新INS消息时间戳，单位us */
    uint64_t last_closed_loop_send_us;                 /**< 调试期成员：最近一次进入闭环指令发送时间戳，单位us */
    uint32_t angle_pid_calculate_count;                /**< 调试期成员：Yaw角度PID累计计算次数 */
    uint32_t pid_calculate_count;                      /**< 调试期成员：角速度PID累计计算次数 */
    uint32_t no_new_message_count;                     /**< 调试期成员：未取得新INS消息的累计次数 */
    uint32_t message_error_count;                      /**< 调试期成员：INS消息接口异常累计次数 */
    uint32_t ins_timeout_count;                        /**< 调试期成员：新INS消息超过50ms的累计检测次数 */
    uint32_t speed_send_count;                         /**< 调试期成员：四路速度成功发送次数 */
    uint32_t speed_send_error_count;                   /**< 调试期成员：四路速度发送失败次数 */
    float target_delta_yaw_deg;                        /**< 调试期成员：源码固定的相对目标Yaw，单位deg */
    float initial_yaw_deg;                             /**< 调试期成员：首次有效INS消息的连续Yaw，单位deg */
    float target_yaw_deg;                              /**< 调试期成员：初始Yaw加相对目标，单位deg */
    float measured_yaw_deg;                            /**< 调试期成员：当前连续Yaw反馈，单位deg */
    float yaw_angle_error_deg;                         /**< 调试期成员：目标减当前Yaw误差，单位deg */
    float target_yaw_rate_dps;                         /**< 调试期成员：角度外环输出目标角速度，范围-90..90deg/s */
    float measured_yaw_rate_dps;                       /**< 调试期成员：本次使用的机体Z轴角速度，单位deg/s */
    float yaw_rate_error_dps;                          /**< 调试期成员：目标减反馈角速度误差，单位deg/s */
    float turn_output;                                 /**< 调试期成员：PID差速输出，当前范围-30..30 */
    float angle_pid_dt_s;                              /**< 调试期成员：Yaw角度PID本次实际计算间隔，单位s */
    float pid_dt_s;                                    /**< 调试期成员：角速度PID本次实际计算间隔，单位s */
    uint8_t closed_loop_send_count;                    /**< 调试期成员：进入闭环指令成功发送次数，范围0..5 */
    uint8_t closed_loop_status;                        /**< 调试期成员：最近一次进入闭环接口状态码 */
    uint8_t subscriber_status;                         /**< 调试期成员：INS订阅者注册状态码 */
    uint8_t message_status;                            /**< 调试期成员：最近一次INS消息读取状态码 */
    uint8_t speed_send_status;                         /**< 调试期成员：最近一次四路速度发送状态码 */
    uint8_t motor_init_ok;                             /**< 调试期成员：1表示电机驱动实例注册成功，0表示失败 */
    uint8_t target_captured;                           /**< 调试期成员：1表示相对Yaw目标已经建立，0表示等待首个新样本 */
    uint8_t pid_started;                               /**< 调试期成员：1表示两级PID已经取得时间基准，0表示等待复位 */
    uint8_t ins_timeout_active;                        /**< 调试期成员：1表示当前新INS消息已超过50ms，0表示未超时 */
} Robot_Chassis_Yaw_Rate_Test_State_s;

extern volatile Robot_Chassis_Yaw_Rate_Test_State_s
    robot_chassis_yaw_rate_test_state; /**< 调试期变量：差速底盘Yaw串级闭环板上观察状态 */

/**
 * @brief  初始化差速底盘Yaw角度与角速度串级闭环调试期测试
 * @note   调试期接口：注册INS订阅者、电机驱动实例以及角度和角速度PID；
 *         必须在消息中心冻结和RTOS任务创建之前调用，测试完成后应删除。
 */
void Robot_Chassis_Yaw_Rate_Test_Init(void);

/**
 * @brief  执行一次差速底盘Yaw角度与角速度串级闭环调试期测试更新
 * @note   调试期接口：由INS成功发布通知唤醒的电机任务调用；每份新消息依次更新
 *         角度外环和角速度内环，新INS消息超过50ms时发送零速。
 */
void Robot_Chassis_Yaw_Rate_Test_Update(void);

#endif /* ROBOT_CHASSIS_YAW_RATE_TEST_H */
