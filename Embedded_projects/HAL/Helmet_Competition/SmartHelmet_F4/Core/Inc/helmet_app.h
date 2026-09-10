#ifndef HELMET_APP_H
#define HELMET_APP_H

/*
 * 文件名：helmet_app.h
 *
 * 文件定位：
 *   智能头盔应用层对外接口声明。
 *
 * 谁会包含这个头文件：
 *   main.c 会包含它，然后调用 HelmetApp_Init()、HelmetApp_OnTick10ms()、
 *   HelmetApp_Task() 这三个入口函数。
 *
 * 为什么应用层只暴露三个函数：
 *   - 初始化入口：完成应用层状态初始化、IMU 初始化、串口启动提示。
 *   - 节拍入口：由 TIM6 中断调用，只记录 10ms tick。
 *   - 主任务入口：由 while(1) 调用，执行真正业务逻辑。
 *
 * 这样设计的好处：
 *   main.c 不需要知道转向灯、姿势不正、跌倒检测内部细节。
 *   后续迁移 FreeRTOS 时，也可以把 HelmetApp_Task() 放进一个任务中执行。
 */

#include "stm32f4xx_hal.h"

/*
 * 头盔应用层接口。
 *
 * HelmetApp_Init()       : 初始化应用层和 LSM6DSO。
 * HelmetApp_OnTick10ms() : TIM6 10ms 中断里调用，只置位节拍。
 * HelmetApp_Task()       : 主循环里调用，真正执行 I2C/姿态/灯光/串口任务。
 */

/*
 * 初始化头盔应用层。
 *
 * 参数说明：
 *   hi2c  : LSM6DSO 所在 I2C 总线句柄，例如 &hi2c1。
 *   huart : 调试串口句柄，例如 &huart1。
 *
 * 调用时机：
 *   main.c 完成 MX_GPIO_Init()、MX_I2C*_Init()、MX_USART*_UART_Init()、
 *   MX_TIM*_Init() 后调用。
 */
void HelmetApp_Init(I2C_HandleTypeDef *hi2c, UART_HandleTypeDef *huart);

/*
 * 10ms 节拍入口。
 *
 * 调用位置：
 *   TIM6 的 HAL_TIM_PeriodElapsedCallback() 中调用。
 *
 * 注意：
 *   这个函数设计为中断上下文可调用，因此内部只做 tick_pending++。
 */
void HelmetApp_OnTick10ms(void);

/*
 * 应用层主任务。
 *
 * 调用位置：
 *   main.c 的 while(1) 中反复调用。
 *
 * 内部完成：
 *   - 按 10ms 节拍读取 IMU。
 *   - 更新转向灯状态机。
 *   - 更新姿势不正判断。
 *   - 更新 free-fall + impact 跌倒状态机。
 *   - 按周期输出串口调试信息。
 */
void HelmetApp_Task(void);

#endif /* HELMET_APP_H */
