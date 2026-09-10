#ifndef HELMET_APP_H
#define HELMET_APP_H

#include "stm32g4xx_hal.h"

/*
 * 头盔应用层接口。
 *
 * HelmetApp_Init()       : 初始化应用层和 LSM6DSO。
 * HelmetApp_OnTick10ms() : TIM6 10ms 中断里调用，只置位节拍。
 * HelmetApp_Task()       : 主循环里调用，真正执行 I2C/姿态/灯光/串口任务。
 */
void HelmetApp_Init(I2C_HandleTypeDef *hi2c, UART_HandleTypeDef *huart);
void HelmetApp_OnTick10ms(void);
void HelmetApp_Task(void);

#endif /* HELMET_APP_H */
