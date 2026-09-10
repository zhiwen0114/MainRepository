/**
 ******************************************************************************
 * @file    bsp_rtos.h
 * @author  Xun Wei
 * @brief   RTOS 板级适配接口声明
 * @note    本文件属于 bsp 层，用于收敛 FreeRTOS 与裸机时基差异。
 *          application 和 module 层不应直接依赖裸机 SysTick 延时。
 ******************************************************************************
 */

#ifndef BSP_RTOS_H
#define BSP_RTOS_H

#include <stdint.h>

/**
 * @brief  判断 FreeRTOS 调度器是否已经运行
 * @retval 1 表示调度器正在运行，0 表示调度器尚未运行或已停止
 */
uint8_t BSP_RTOS_Is_Scheduler_Running(void);

/**
 * @brief  保存当前中断状态并进入临界区
 * @retval 进入前的中断状态，0 表示中断开启，1 表示中断关闭
 * @note   返回值必须原样传给 BSP_RTOS_Exit_Critical()；支持调度器启动前、普通任务中和嵌套调用。
 *         临界区内禁止执行延时、阻塞或耗时操作。
 */
uint32_t BSP_RTOS_Enter_Critical(void);

/**
 * @brief  退出临界区并恢复进入前的中断状态
 * @param  interrupt_state BSP_RTOS_Enter_Critical() 返回的中断状态，必须原样传入
 * @note   本函数必须与 BSP_RTOS_Enter_Critical() 成对且按嵌套逆序调用。
 */
void BSP_RTOS_Exit_Critical(uint32_t interrupt_state);

/**
 * @brief  执行毫秒级延时
 * @param  delay_ms 延时时间，单位 ms；为 0 时立即返回
 * @note   调度器运行前使用裸机阻塞延时，调度器运行后使用 FreeRTOS 任务延时。
 *         本函数禁止在中断上下文中调用。
 */
void BSP_RTOS_Delay_Ms(uint32_t delay_ms);

#endif /* BSP_RTOS_H */
