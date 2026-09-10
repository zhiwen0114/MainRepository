/**
 ******************************************************************************
 * @file    robot_daemon.c
 * @author  Xun Wei
 * @brief   机器人软件守护应用实现
 * @note    当前组合通用 Daemon module 与INS任务结果，零偏校准完成并首次成功发布姿态后
 *          才启动运行期监测；离线时只保留诊断，不执行自动恢复。
 ******************************************************************************
 */

#include "robot_daemon.h"

#include <stddef.h>
#include <string.h>

#include "bsp_rtos.h"
#include "bsp_time.h"
#include "ins.h"

#define ROBOT_DAEMON_INS_TIMEOUT_US 50000ULL /**< INS运行期超时时间，单位us */

/**
 * @brief 机器人软件守护应用私有运行实例
 */
typedef struct
{
    DaemonInstance* ins_instance;                   /**< INS Daemon实例，由module静态池持有，启动前为空 */
    Robot_Daemon_INS_Diagnostics_s ins_diagnostics; /**< INS软件守护正式运行诊断 */
} Robot_DaemonInstance;

static Robot_DaemonInstance robot_daemon_instance = {0}; /**< 机器人软件守护应用私有单例 */

/**
 * @brief  刷新INS软件守护正式运行诊断
 * @param  current_us 当前全局时间戳，单位us
 * @note   先从Daemon module取得一致快照，再用短临界区更新application诊断。
 */
static void Robot_Daemon_Refresh_INS_Diagnostics(uint64_t current_us)
{
    Daemon_Diagnostics_s daemon_diagnostics = {0};
    DaemonInstance* instance = NULL;
    Daemon_Status_e daemon_status = DAEMON_STATUS_NOT_REGISTERED;
    uint32_t interrupt_state = BSP_RTOS_Enter_Critical();

    instance = robot_daemon_instance.ins_instance;
    BSP_RTOS_Exit_Critical(interrupt_state);

    if (instance != NULL)
    {
        daemon_status = Daemon_Get_Diagnostics(instance, &daemon_diagnostics);
    }

    interrupt_state = BSP_RTOS_Enter_Critical();
    robot_daemon_instance.ins_diagnostics.current_us = current_us;
    robot_daemon_instance.ins_diagnostics.daemon_diagnostics_status =
        (uint8_t)daemon_status;

    if (daemon_status == DAEMON_STATUS_OK)
    {
        robot_daemon_instance.ins_diagnostics.timeout_us = daemon_diagnostics.timeout_us;
        robot_daemon_instance.ins_diagnostics.last_feed_us = daemon_diagnostics.last_feed_us;
        robot_daemon_instance.ins_diagnostics.elapsed_us =
            (current_us >= daemon_diagnostics.last_feed_us) ?
                (current_us - daemon_diagnostics.last_feed_us) :
                0U;
        robot_daemon_instance.ins_diagnostics.feed_count = daemon_diagnostics.feed_count;
        robot_daemon_instance.ins_diagnostics.online_transition_count =
            daemon_diagnostics.online_transition_count;
        robot_daemon_instance.ins_diagnostics.offline_transition_count =
            daemon_diagnostics.offline_transition_count;
        robot_daemon_instance.ins_diagnostics.state = daemon_diagnostics.state;
    }
    BSP_RTOS_Exit_Critical(interrupt_state);
}

/**
 * @brief  初始化机器人软件守护应用
 * @note   本函数只初始化运行状态，不会在INS零偏校准完成前注册看门狗。
 */
void Robot_Daemon_Init(void)
{
    memset(&robot_daemon_instance, 0, sizeof(robot_daemon_instance));
    robot_daemon_instance.ins_diagnostics.current_us = BSP_Time_Get_Us();
    robot_daemon_instance.ins_diagnostics.timeout_us = ROBOT_DAEMON_INS_TIMEOUT_US;
    robot_daemon_instance.ins_diagnostics.state = DAEMON_STATE_OFFLINE;
    robot_daemon_instance.ins_diagnostics.ins_task_status = INS_STATUS_OUTPUT_NOT_READY;
    robot_daemon_instance.ins_diagnostics.register_status = DAEMON_STATUS_NOT_REGISTERED;
    robot_daemon_instance.ins_diagnostics.daemon_diagnostics_status =
        DAEMON_STATUS_NOT_REGISTERED;
}

/**
 * @brief  根据一次INS任务结果启动或喂养INS看门狗
 * @param  ins_task_status 本次INS_Task返回状态码
 * @note   只有完整姿态更新并成功发布时才注册或喂狗；校准未完成及运行错误均不会喂狗。
 */
void Robot_Daemon_Feed_INS(uint8_t ins_task_status)
{
    Daemon_Init_Config_s config = {0};
    DaemonInstance* instance = NULL;
    DaemonInstance* new_instance = NULL;
    Daemon_Status_e status = DAEMON_STATUS_OK;
    uint64_t current_us = BSP_Time_Get_Us();
    uint32_t interrupt_state = BSP_RTOS_Enter_Critical();

    robot_daemon_instance.ins_diagnostics.ins_task_status = ins_task_status;
    instance = robot_daemon_instance.ins_instance;
    BSP_RTOS_Exit_Critical(interrupt_state);

    if (ins_task_status != INS_STATUS_OK)
    {
        Robot_Daemon_Refresh_INS_Diagnostics(current_us);
        return;
    }

    if (instance == NULL)
    {
        config.timeout_us = ROBOT_DAEMON_INS_TIMEOUT_US;
        config.owner_id = NULL;
        config.state_changed_callback = NULL;
        status = Daemon_Register(&config, current_us, &new_instance);

        interrupt_state = BSP_RTOS_Enter_Critical();
        robot_daemon_instance.ins_diagnostics.register_status = (uint8_t)status;
        if (status == DAEMON_STATUS_OK)
        {
            robot_daemon_instance.ins_instance = new_instance;
            robot_daemon_instance.ins_diagnostics.watchdog_started = 1U;
        }
        BSP_RTOS_Exit_Critical(interrupt_state);
    } else
    {
        status = Daemon_Feed(instance, current_us);
        interrupt_state = BSP_RTOS_Enter_Critical();
        robot_daemon_instance.ins_diagnostics.feed_status = (uint8_t)status;
        BSP_RTOS_Exit_Critical(interrupt_state);
    }

    Robot_Daemon_Refresh_INS_Diagnostics(current_us);
}

/**
 * @brief  执行一次机器人软件守护集中检测
 * @note   当前应由Daemon任务每10 ms调用；INS离线时只更新诊断状态，不执行复位或重启。
 */
void Robot_Daemon_Update(void)
{
    uint64_t current_us = BSP_Time_Get_Us();
    Daemon_Status_e status = Daemon_Update_All(current_us);
    uint32_t interrupt_state = BSP_RTOS_Enter_Critical();

    robot_daemon_instance.ins_diagnostics.update_status = (uint8_t)status;
    BSP_RTOS_Exit_Critical(interrupt_state);
    Robot_Daemon_Refresh_INS_Diagnostics(current_us);
}

/**
 * @brief  获取INS软件守护正式运行诊断
 * @param  diagnostics 调用者持有的诊断输出，不允许为空
 * @retval ROBOT_DAEMON_STATUS_OK表示读取成功
 * @retval ROBOT_DAEMON_STATUS_NULL表示输出指针为空
 * @retval ROBOT_DAEMON_STATUS_INS_NOT_STARTED表示INS看门狗尚未注册，同时仍会返回启动阶段诊断
 */
uint8_t Robot_Daemon_Get_INS_Diagnostics(Robot_Daemon_INS_Diagnostics_s* diagnostics)
{
    uint32_t interrupt_state = 0U;

    if (diagnostics == NULL)
    {
        return ROBOT_DAEMON_STATUS_NULL;
    }

    interrupt_state = BSP_RTOS_Enter_Critical();
    *diagnostics = robot_daemon_instance.ins_diagnostics;
    BSP_RTOS_Exit_Critical(interrupt_state);

    return (diagnostics->watchdog_started != 0U) ?
               ROBOT_DAEMON_STATUS_OK :
               ROBOT_DAEMON_STATUS_INS_NOT_STARTED;
}
