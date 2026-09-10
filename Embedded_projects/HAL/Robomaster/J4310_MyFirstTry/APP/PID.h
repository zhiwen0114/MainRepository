
//
// Created by YZW on 2026/7/24.
//

#ifndef J4340_MYFIRSTTRY_PID_H
#define J4340_MYFIRSTTRY_PID_H

#include "../Core/Inc/main.h"


/*
 * 单环PID
 */
typedef struct {
    float kp;
    float ki;
    float kd;

    //积分累计量
    float integral;

    //上一次误差
    float prev_error;

    //输出上限幅 V_MAX T_MAX
    float out_max;

    //输出下限幅
    float out_min;

    //积分限幅
    float integral_max;
}PID_TypeDef;

/*
 * 串级PID ：位置环PD+速度环PI
 *
 */
typedef struct {

    PID_TypeDef outer; //位置环
    PID_TypeDef inner; //速度环

    //外环算出的速度目标，供内环使用和VOFA观察
    float velocity_setpoint;

}Cascade_PID_TypeDef;

/**
 * 复位PID内部状态。
 * 清零积分累积和上次误差。电机使能前或目标突变时应调用，
 * 防止历史积分导致启动猛冲。
 */
void PID_Reset(PID_TypeDef *pid);

/*
 * 位置环PID计算
 *
 *  pid       PID实例。
 *  setpoint  本次目标值。
 *  measured  本次实测值。
 *  dt        本次周期，单位秒。
 * return 限幅后的输出。
 */
float PID_Calculate(PID_TypeDef *pid, float setpoint, float measured, float dt);

/**
 * @brief 串级PID计算。
 *
 * 外环(位置PD)根据位置误差算出目标速度，限幅后送内环；
 * 内环(速度PI)根据速度误差算出力矩，限幅后返回，用于MIT帧t_ff。
 *
 * c  串级PID实例。
 * pos_setpoint 目标位置 rad。
 * pos_measured 实测位置 rad。
 * vel_measured 实测速度 rad/s。
 *      dt      本次周期，单位秒。
 * @return 力矩t_ff，单位N·m。
 *
 */
float Cascade_PID_Calculate(Cascade_PID_TypeDef *c,
                            float pos_setpoint,
                            float pos_measured,
                            float vel_measured,
                            float dt);

#endif //J4340_MYFIRSTTRY_PID_H