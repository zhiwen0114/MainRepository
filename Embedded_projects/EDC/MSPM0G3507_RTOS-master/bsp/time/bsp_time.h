/**
 ******************************************************************************
 * @file    bsp_time.h
 * @author  Xun Wei
 * @brief   全局微秒时间戳 BSP 接口声明
 * @note    本文件属于 bsp 层，使用板级 32 位定时器提供单调递增时间戳。
 *          当前 MSPM0G3507 实现占用 TIMG12，不依赖 FreeRTOS SysTick。
 ******************************************************************************
 */

#ifndef BSP_TIME_H
#define BSP_TIME_H

#include <stdint.h>

/**
 * @brief 全局时间戳 BSP 状态码
 */
typedef enum
{
    BSP_TIME_STATUS_OK = 0U,        /**< 初始化成功或时间戳已经初始化 */
    BSP_TIME_STATUS_TIMER_BUSY = 1U /**< TIMG12 已被其他类型的定时器功能占用 */
} BSP_Time_Status_e;

/**
 * @brief  初始化全局微秒时间戳
 * @retval BSP_TIME_STATUS_OK 初始化成功或已经初始化
 * @retval BSP_TIME_STATUS_TIMER_BUSY TIMG12 已被其他类型的定时器功能占用
 * @note   当前实现要求 TIMG12 总线时钟为 80 MHz，将其配置为 10 MHz 自由运行计数器，
 *         并在读取时统一换算为微秒。
 *         本函数不会使用动态内存，应在首次读取时间戳前调用一次。
 */
uint8_t BSP_Time_Init(void);

/**
 * @brief  获取从 BSP_Time_Init 完成后开始累计的全局时间戳
 * @return 单调递增时间戳，单位 us；未初始化时返回 0
 * @note   本函数可在任务和中断上下文调用。为正确识别 32 位硬件计数器回绕，
 *         相邻两次调用间隔必须小于约 7.16 分钟。
 */
uint64_t BSP_Time_Get_Us(void);

/**
 * @brief  获取同一调用者相邻两次调用之间的时间间隔
 * @param  last_time_us 调用者持有的上次时间戳，单位us；首次使用前必须清零，允许为空
 * @return 时间间隔，单位s；首次调用、时间戳未初始化、空指针或时间戳倒退时返回0.0f
 * @note   本函数会在每次有效调用时更新last_time_us。每个任务、控制器或算法实例必须持有
 *         独立变量，禁止多个无关调用者共享同一个last_time_us。
 */
float BSP_Time_Get_Delta_T(uint64_t* last_time_us);

#endif /* BSP_TIME_H */
