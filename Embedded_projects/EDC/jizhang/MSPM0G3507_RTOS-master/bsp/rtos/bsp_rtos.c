/**
 ******************************************************************************
 * @file    bsp_rtos.c
 * @author  Xun Wei
 * @brief   RTOS 板级适配实现
 * @note    当前实现用于隔离裸机 SysTick 延时与 FreeRTOS tick。
 ******************************************************************************
 */

#include "bsp_rtos.h"

#include "FreeRTOS.h"
#include "task.h"
#include "zf_driver_delay.h"

/**
 * @brief  判断 FreeRTOS 调度器是否已经运行
 * @retval 1 表示调度器正在运行，0 表示调度器尚未运行或已停止
 */
uint8_t BSP_RTOS_Is_Scheduler_Running(void)
{
    return (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) ? 1U : 0U;
}

/**
 * @brief  保存当前中断状态并进入临界区
 * @retval 进入前的中断状态，0 表示中断开启，1 表示中断关闭
 * @note   当前 MSPM0G3507 FreeRTOS 端口返回进入前的 PRIMASK，并立即关闭中断，
 *         因而不会破坏调用者已经关闭的中断状态，也支持按保存值进行嵌套恢复。
 */
uint32_t BSP_RTOS_Enter_Critical(void)
{
    return taskENTER_CRITICAL_FROM_ISR();
}

/**
 * @brief  退出临界区并恢复进入前的中断状态
 * @param  interrupt_state BSP_RTOS_Enter_Critical() 返回的中断状态，必须原样传入
 * @note   通过恢复保存的 PRIMASK 保证内层临界区退出时不会提前开启中断。
 */
void BSP_RTOS_Exit_Critical(uint32_t interrupt_state)
{
    taskEXIT_CRITICAL_FROM_ISR(interrupt_state);
}

/**
 * @brief  执行毫秒级延时
 * @param  delay_ms 延时时间，单位 ms；为 0 时立即返回
 * @note   调度器运行前使用裸机阻塞延时，调度器运行后使用 FreeRTOS 任务延时。
 *         本函数禁止在中断上下文中调用。
 */
void BSP_RTOS_Delay_Ms(uint32_t delay_ms)
{
    if (delay_ms == 0U)
    {
        return;
    }

    if (BSP_RTOS_Is_Scheduler_Running() != 0U)
    {
        vTaskDelay(pdMS_TO_TICKS(delay_ms));
    } else
    {
        system_delay_ms(delay_ms);
    }
}
