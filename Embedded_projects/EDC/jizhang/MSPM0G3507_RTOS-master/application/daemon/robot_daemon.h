/**
 ******************************************************************************
 * @file    robot_daemon.h
 * @author  Xun Wei
 * @brief   机器人软件守护应用接口声明
 * @note    本文件属于 application 层，负责将通用 Daemon module 与具体业务任务组合。
 *          当前仅监测 INS 有效姿态发布链路，离线时只记录状态，不执行自动恢复。
 ******************************************************************************
 */

#ifndef ROBOT_DAEMON_H
#define ROBOT_DAEMON_H

#include <stdint.h>

#include "daemon.h"

/**
 * @brief 机器人软件守护应用状态码
 */
typedef enum
{
    ROBOT_DAEMON_STATUS_OK = 0U,             /**< 操作成功 */
    ROBOT_DAEMON_STATUS_NULL = 1U,           /**< 输出指针为空 */
    ROBOT_DAEMON_STATUS_INS_NOT_STARTED = 2U /**< INS尚未产生有效输出，看门狗未注册 */
} Robot_Daemon_Status_e;

/**
 * @brief INS软件守护正式运行诊断
 */
typedef struct
{
    uint64_t current_us;               /**< 读取诊断时的全局时间戳，单位us */
    uint64_t timeout_us;               /**< INS运行期超时时间，单位us */
    uint64_t last_feed_us;             /**< 最近一次INS有效姿态发布时间戳，单位us */
    uint64_t elapsed_us;               /**< 当前时间与最近喂狗时间差，单位us */
    uint32_t feed_count;               /**< 累计成功喂狗次数 */
    uint32_t online_transition_count;  /**< 累计离线恢复在线次数 */
    uint32_t offline_transition_count; /**< 累计在线转离线次数 */
    Daemon_State_e state;              /**< 当前Daemon状态；未启动时为DAEMON_STATE_OFFLINE */
    uint8_t watchdog_started;          /**< 0表示INS看门狗未注册，1表示已经启动 */
    uint8_t ins_task_status;           /**< 最近一次INS_Task返回状态码 */
    uint8_t register_status;           /**< 最近一次Daemon注册状态码 */
    uint8_t feed_status;               /**< 最近一次Daemon喂狗状态码 */
    uint8_t update_status;             /**< 最近一次Daemon集中检测状态码 */
    uint8_t daemon_diagnostics_status; /**< 最近一次Daemon诊断读取状态码 */
} Robot_Daemon_INS_Diagnostics_s;

/**
 * @brief  初始化机器人软件守护应用
 * @note   本函数只初始化运行状态，不会在INS零偏校准完成前注册看门狗。
 */
void Robot_Daemon_Init(void);

/**
 * @brief  根据一次INS任务结果启动或喂养INS看门狗
 * @param  ins_task_status 本次INS_Task返回状态码
 * @note   只有完整姿态更新并成功发布时才注册或喂狗；校准未完成及运行错误均不会喂狗。
 */
void Robot_Daemon_Feed_INS(uint8_t ins_task_status);

/**
 * @brief  执行一次机器人软件守护集中检测
 * @note   当前应由Daemon任务每10 ms调用；INS离线时只更新诊断状态，不执行复位或重启。
 */
void Robot_Daemon_Update(void);

/**
 * @brief  获取INS软件守护正式运行诊断
 * @param  diagnostics 调用者持有的诊断输出，不允许为空
 * @retval ROBOT_DAEMON_STATUS_OK表示读取成功
 * @retval ROBOT_DAEMON_STATUS_NULL表示输出指针为空
 * @retval ROBOT_DAEMON_STATUS_INS_NOT_STARTED表示INS看门狗尚未注册，同时仍会返回启动阶段诊断
 */
uint8_t Robot_Daemon_Get_INS_Diagnostics(Robot_Daemon_INS_Diagnostics_s* diagnostics);

#endif /* ROBOT_DAEMON_H */
