//
// Created by YZW on 2026/7/24.
//

#include "PID.h"

/*
 * 软件允许的最大机械速度，单位rad/s。
 * 它与MIT协议的速度映射范围DM_MOTOR_V_MAX不同。
 * 在软件层用，所以定义在PID.c
 */
#define DM_MOTOR_SAFE_VELOCITY_MAX 33.5F

void PID_Reset(PID_TypeDef *pid) {
    if (pid == NULL) {
        return;
    }
    pid->integral = 0.0F;
    pid->prev_error = 0.0F;
}

float PID_Calculate(PID_TypeDef *pid, float setpoint, float measured, float dt) {
    float error;
    float output;
    float derivate;

    error = setpoint - measured;

    if (pid->kd != 0.0F)
    {
        derivate = (error - pid->prev_error) / dt;
    } else derivate = 0.0F;

    pid->prev_error = error;

    if (pid->ki != 0.0F) {
        pid->integral += error* dt;

        //积分抗饱和限幅
        if (pid->integral > pid->integral_max) {
            pid->integral = pid->integral_max;
        } else if (pid->integral < -pid->integral_max) {
            pid->integral = -pid->integral_max;
        }
    }

    output = pid->kp * error
    + pid->ki * pid->integral
    + pid->kd * derivate;

    /* 输出限幅 */
    if (output > pid->out_max) {
        output = pid->out_max;
    } else if (output < pid->out_min) {
        output = pid->out_min;
    }

    return output;
}
float Cascade_PID_Calculate(Cascade_PID_TypeDef *c,
                            float pos_setpoint,
                            float pos_measured,
                            float vel_measured,
                            float dt)
{
    if (c == NULL) {
        return 0.0F;
    }

    /*
     * 外环(位置PD)：位置误差→目标速度。
     * 输出已被PID_Calculate限幅在±V_MAX，
     * 保证不会向内环要一个电机到不了的速度。
     */
    c->velocity_setpoint =
        //-20;
        PID_Calculate(&c->outer,pos_setpoint,pos_measured,dt);


    /*
     * 限制速度目标，防止上位机或程序给出超过机械允许范围的值。
     */
    if (c->velocity_setpoint > DM_MOTOR_SAFE_VELOCITY_MAX)
    {
        c->velocity_setpoint = DM_MOTOR_SAFE_VELOCITY_MAX;
    }
    else if (c->velocity_setpoint < -DM_MOTOR_SAFE_VELOCITY_MAX)
    {
        c->velocity_setpoint = -DM_MOTOR_SAFE_VELOCITY_MAX;
    }


    /*
     * 内环(速度PI)：速度误差→力矩t_ff。
     * 输出限幅在±T_MAX，正好对应MIT帧t_ff的物理范围。
     */
    return PID_Calculate(
        &c->inner,
        c->velocity_setpoint,
        vel_measured,
        dt);
}
