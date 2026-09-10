/**
 ******************************************************************************
 * @file    robot_line_tracker_live_test.h
 * @author  Xun Wei
 * @brief   GS08RA实时循迹与直角弯组合调试期测试入口声明
 * @note    本文件属于 application 层，用于验证实时循迹、方向记忆、丢线直行补偿、
 *          Yaw串级闭环转向、重新识线和异常零速。
 ******************************************************************************
 */

#ifndef ROBOT_LINE_TRACKER_LIVE_TEST_H
#define ROBOT_LINE_TRACKER_LIVE_TEST_H

#include <stdint.h>

#include "gs08ra.h"
#include "line_tracker.h"
#include "msp_motor_driver.h"

/**
 * @brief 直角弯组合控制调试期状态
 */
typedef enum
{
    ROBOT_LINE_TRACKER_LIVE_TEST_STATE_FOLLOW_LINE = 0U,    /**< 调试期枚举成员：正常循迹 */
    ROBOT_LINE_TRACKER_LIVE_TEST_STATE_CORNER_FORWARD = 1U, /**< 调试期枚举成员：丢线后定时直行 */
    ROBOT_LINE_TRACKER_LIVE_TEST_STATE_YAW_TURN = 2U,       /**< 调试期枚举成员：Yaw串级闭环转向 */
    ROBOT_LINE_TRACKER_LIVE_TEST_STATE_WAIT_LINE = 3U,      /**< 调试期枚举成员：转向完成后零速等待重新识线 */
    ROBOT_LINE_TRACKER_LIVE_TEST_STATE_FAULT_STOP = 4U      /**< 调试期枚举成员：扫描、计算或INS异常后锁定零速 */
} Robot_Line_Tracker_Live_Test_Run_State_e;

/**
 * @brief GS08RA实时循迹与直角弯组合调试期测试状态
 * @note  调试期结构体：供调试器观察灰度、循迹PID、直角弯状态、Yaw串级闭环和异常计数。
 */
typedef struct
{
    uint16_t latest_values[GS08RA_CHANNEL_COUNT];      /**< 调试期成员：最近一次成功扫描的通道0到7灰度值 */
    LineTracker_Output_s output;                       /**< 调试期成员：最近一次位置解算的完整输出 */
    float target_position;                             /**< 调试期成员：循迹中心参考值，当前使用实测物理居中补偿+0.18 */
    float position_error;                              /**< 调试期成员：PID误差，等于目标位置减实测位置 */
    float steering_correction;                         /**< 调试期成员：PID转向修正值，正值表示向左、负值表示向右 */
    float base_speed;                                  /**< 调试期成员：源码配置的基础前进速度，当前为10 */
    float pid_dt_s;                                    /**< 调试期成员：最近一次PID计算时间间隔，单位s */
    float initial_yaw_deg;                             /**< 调试期成员：开始原地转向时的连续Yaw，单位deg */
    float target_yaw_deg;                              /**< 调试期成员：直角弯目标连续Yaw，单位deg */
    float measured_yaw_deg;                            /**< 调试期成员：最近一次INS连续Yaw反馈，单位deg */
    float measured_yaw_rate_dps;                       /**< 调试期成员：最近一次机体Z轴角速度，单位deg/s */
    float yaw_angle_error_deg;                         /**< 调试期成员：目标Yaw减当前Yaw，单位deg */
    float target_yaw_rate_dps;                         /**< 调试期成员：Yaw角度外环输出，范围-90..90deg/s */
    float yaw_rate_error_dps;                          /**< 调试期成员：目标角速度减反馈角速度，单位deg/s */
    float yaw_turn_output;                             /**< 调试期成员：Yaw角速度内环差速输出，范围-30..30 */
    float yaw_angle_pid_dt_s;                          /**< 调试期成员：Yaw角度外环本次实际计算间隔，单位s */
    float yaw_rate_pid_dt_s;                           /**< 调试期成员：Yaw角速度内环本次实际计算间隔，单位s */
    int16_t motor_speed[MSP_MOTOR_DRIVER_MOTOR_COUNT]; /**< 调试期成员：最近一次请求的四路速度，循迹范围0..20、Yaw转向范围-30..30；0为右后轮，2为左后轮 */
    int16_t turn_speed;                                /**< 调试期成员：循迹修正映射后的差速量，范围-10..10 */
    uint64_t last_closed_loop_send_us;                 /**< 调试期成员：最近一次进入闭环指令发送时间，单位us */
    uint64_t last_speed_send_us;                       /**< 调试期成员：最近一次四路速度发送时间，单位us */
    uint64_t corner_direction_update_us;               /**< 调试期成员：最近一次明显转向趋势时间，单位us */
    uint64_t corner_forward_start_us;                  /**< 调试期成员：直角弯直行补偿起始时间，单位us */
    uint64_t corner_forward_elapsed_us;                /**< 调试期成员：当前直行补偿已持续时间，单位us */
    uint64_t last_ins_message_us;                      /**< 调试期成员：最近一次新INS消息时间，单位us */
    uint64_t yaw_settle_start_us;                      /**< 调试期成员：Yaw首次进入允许误差带的时间，单位us */
    uint32_t scan_success_count;                       /**< 调试期成员：GS08RA成功扫描累计次数 */
    uint32_t scan_error_count;                         /**< 调试期成员：GS08RA扫描失败累计次数 */
    uint32_t position_valid_count;                     /**< 调试期成员：取得有效黑线位置的累计次数 */
    uint32_t lost_line_count;                          /**< 调试期成员：全白等场景判定丢线的累计次数 */
    uint32_t calculate_error_count;                    /**< 调试期成员：除丢线外的位置解算错误累计次数 */
    uint32_t pid_calculate_count;                      /**< 调试期成员：有效位置触发PID计算的累计次数 */
    uint32_t pid_reset_count;                          /**< 调试期成员：无效位置或扫描错误触发PID清零的累计次数 */
    uint32_t speed_send_count;                         /**< 调试期成员：四路速度成功发送累计次数 */
    uint32_t speed_send_error_count;                   /**< 调试期成员：四路速度发送失败累计次数 */
    uint32_t closed_loop_send_error_count;             /**< 调试期成员：进入闭环指令发送失败累计次数 */
    uint32_t corner_trigger_count;                     /**< 调试期成员：满足方向证据并进入直角弯流程的累计次数 */
    uint32_t corner_no_direction_count;                /**< 调试期成员：无近期方向证据的普通丢线累计次数 */
    uint32_t corner_complete_count;                    /**< 调试期成员：Yaw到位并进入等待识线的累计次数 */
    uint32_t yaw_angle_pid_calculate_count;            /**< 调试期成员：Yaw角度外环累计计算次数 */
    uint32_t yaw_rate_pid_calculate_count;             /**< 调试期成员：Yaw角速度内环累计计算次数 */
    uint32_t no_new_ins_message_count;                 /**< 调试期成员：INS暂无新消息累计次数，属于正常轮询结果 */
    uint32_t ins_message_error_count;                  /**< 调试期成员：INS消息读取异常累计次数 */
    uint32_t ins_timeout_count;                        /**< 调试期成员：Yaw转向期间INS超过50ms未更新的累计次数 */
    uint8_t gs08ra_init_status;                        /**< 调试期成员：GS08RA_Init返回状态码 */
    uint8_t line_tracker_init_status;                  /**< 调试期成员：LineTracker_Init返回状态码 */
    uint8_t scan_status;                               /**< 调试期成员：最近一次GS08RA_Scan_Read状态码 */
    uint8_t line_tracker_status;                       /**< 调试期成员：最近一次LineTracker_Calculate状态码 */
    uint8_t closed_loop_status;                        /**< 调试期成员：最近一次进入闭环指令状态码 */
    uint8_t speed_send_status;                         /**< 调试期成员：最近一次四路速度发送状态码 */
    uint8_t ins_subscriber_status;                     /**< 调试期成员：INS话题订阅者注册状态码 */
    uint8_t ins_message_status;                        /**< 调试期成员：最近一次INS消息读取状态码 */
    uint8_t closed_loop_send_count;                    /**< 调试期成员：进入闭环指令成功发送次数，范围0..5 */
    uint8_t motor_init_ok;                             /**< 调试期成员：1表示电机驱动实例注册成功，0表示失败 */
    int8_t corner_direction_candidate;                 /**< 调试期成员：近期方向证据，+1左转、-1右转、0无证据 */
    int8_t corner_direction;                           /**< 调试期成员：本次锁存方向，+1左转、-1右转、0未锁存 */
    uint8_t run_state;                                 /**< 调试期成员：当前Robot_Line_Tracker_Live_Test_Run_State_e */
    uint8_t yaw_target_captured;                       /**< 调试期成员：1表示已根据当前Yaw建立±90°目标 */
    uint8_t ins_timeout_active;                        /**< 调试期成员：1表示Yaw转向期间INS消息已经超时 */
    uint8_t control_output_valid;                      /**< 调试期成员：1表示本轮PID输出有效，0表示输出已清零且禁止使用 */
    uint8_t initialized;                               /**< 调试期成员：1表示传感器、位置算法、电机和INS订阅者均初始化成功 */
} Robot_Line_Tracker_Live_Test_State_s;

extern volatile Robot_Line_Tracker_Live_Test_State_s
    robot_line_tracker_live_test_state; /**< 调试期变量：实时循迹完整链路观察状态 */

/**
 * @brief  初始化GS08RA实时循迹与直角弯组合测试
 * @note   调试期接口：注入板卡引脚、实测标定、循迹PID、Yaw串级PID、电机和INS订阅配置；
 *         直角弯完整链路验收后应删除或收敛为正式底盘控制。
 */
void Robot_Line_Tracker_Live_Test_Init(void);

/**
 * @brief  执行一次GS08RA循迹、直角弯直行补偿和Yaw转向状态机
 * @note   调试期接口：由Robot任务连续调用；GS08RA为单实例，不允许其他任务并发扫描；
 *         普通丢线保持零速，只有近期存在明确方向证据时才执行直角弯流程。
 */
void Robot_Line_Tracker_Live_Test_Update(void);

#endif /* ROBOT_LINE_TRACKER_LIVE_TEST_H */
