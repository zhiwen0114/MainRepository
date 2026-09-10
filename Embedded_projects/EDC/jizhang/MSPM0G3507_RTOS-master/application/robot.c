/**
 ******************************************************************************
 * @file    robot.c
 * @author  Xun Wei
 * @brief   机器人应用初始化实现
 * @note    负责初始化消息中心、正式INS链和应用任务。
 *          当前启动GS08RA循迹、直角弯定时直行和Yaw串级闭环转向的调试期组合测试。
 ******************************************************************************
 */

#include "robot.h"

#include "bsp_time.h"
#include "ins.h"
#include "robot_daemon.h"
#include "robot_line_tracker_live_test.h"
#include "message_center.h"

/**
 * @brief  初始化机器人应用
 * @note   先初始化消息中心和正式全局时基；INS在本函数内阻塞完成静止校准和首帧发布，
 *         成功后才初始化循迹电机、冻结消息注册表并创建RTOS任务。
 */
void Robot_Init(void)
{
    __disable_irq();

    (void)MessageCenter_Init();
    (void)BSP_Time_Init();

    // Chassis_Init();

    if (INS_Init() != INS_STATUS_OK)
    {
        /*
         * INS初始化失败时不注册电机、不创建任务，主函数随后只会启动FreeRTOS空闲任务，
         * 保证姿态不可用时底盘不会被本应用驱动。
         */
        __enable_irq();
        return;
    }
    Robot_Line_Tracker_Live_Test_Init();
    Robot_Daemon_Init();

    (void)MessageCenter_Freeze_Registry();
    OSTask_Init();

    __enable_irq();
}
