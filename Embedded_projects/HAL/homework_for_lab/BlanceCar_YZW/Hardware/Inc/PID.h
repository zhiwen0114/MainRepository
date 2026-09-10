//
// Created by YZW on 2026/5/17.
//

#ifndef BLANCECAR_YZW_PID_H
#define BLANCECAR_YZW_PID_H

#include "stdint.h"
#include "encoder.h"
#include "motor.h"
#include "mpu6050.h"
//自立环PWM调节
int Balance(float angle, float gyro_x);
//速度环PWM调节
int Velocity(int encoder_left, int encoder_right, int move_cmd);
//转向环PWM调节
int Turn(float gyro_z, int turn_cmd);
//小车控制(姿态角由卡尔曼滤波输出, move_cmd/turn_cmd为运动指令)
void Control(const MPU6050_t *mpu, int move_cmd, int turn_cmd);
#endif //BLANCECAR_YZW_PID_H