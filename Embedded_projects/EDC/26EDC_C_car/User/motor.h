#include "ti_msp_dl_config.h"

#ifndef __MOTOR_H
#define __MOTOR_H

void motor_Set_Right(int8_t PWM);
void motor_Set_Left(int8_t PWM);

/**
 * @brief 对左右轮执行TB6612主动短路制动
 * @note 先将两路PWM清零，再把AIN1/AIN2和BIN1/BIN2同时置高；
 *       本接口当前只用于终点锁定停车，其他停车路径保持原行为。
 */
void motor_Brake_All(void);

#endif
