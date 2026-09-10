/**
******************************************************************************
* @file    robot_task.h
* @author  Xun Wei
* @brief
* @note
******************************************************************************
*/

#ifndef ROBOT_TASK_H
#define ROBOT_TASK_H

#include <stdint.h>

/**
 * @brief RTOS 应用任务创建结果
 * @note  调试期枚举：每一位表示一个任务是否创建成功，便于调试器直接观察。
 */
typedef enum
{
    OS_TASK_CREATE_LED_OK = (1U << 0U),           /**< 调试期成员：LED 测试任务创建成功 */
    OS_TASK_CREATE_MOTOR_CONTROL_OK = (1U << 1U), /**< 调试期成员：电机控制任务创建成功 */
    OS_TASK_CREATE_INS_OK = (1U << 2U),           /**< 调试期成员：姿态解算任务创建成功 */
    OS_TASK_CREATE_ROBOT_OK = (1U << 3U),         /**< 调试期成员：机器人应用任务创建成功 */
    OS_TASK_CREATE_VISION_OK = (1U << 4U),        /**< 调试期成员：视觉通信任务创建成功 */
    OS_TASK_CREATE_DEAMON_OK = (1U << 5U)         /**< 调试期成员：后台守护任务创建成功 */
} OSTask_Create_Flag_e;

/**
 * @brief  创建 RTOS 应用任务
 * @note   本函数应在 vTaskStartScheduler() 之前调用。
 */
void OSTask_Init(void);

/**
 * @brief  获取 RTOS 应用任务创建结果
 * @retval 任务创建结果位图，位定义见 OSTask_Create_Flag_e
 * @note   调试期接口：该接口主要用于调试阶段观察任务创建是否完整成功。
 */
uint32_t OSTask_Get_Create_Flags(void);

#endif /* ROBOT_TASK_H */
