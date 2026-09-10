/**
 ******************************************************************************
 * @file    controller.c
 * @author  Xun Wei
 * @brief   PID 控制器实现
 * @date    2026-04-25
 ******************************************************************************
 */

#include "controller.h"

#include <math.h>
#include <string.h>

#include "bsp_time.h"

/**
 * @brief   计算梯形积分
 * @param   pid PID 实例指针
 */
static void PID_Trapezoid_Integral(PIDInstance* pid)
{
    pid->iterm = pid->ki * ((pid->err + pid->last_err) * 0.5f) * pid->dt;
}

/**
 * @brief   计算变速积分
 * @param   pid PID 实例指针
 */
static void PID_Changing_Integration_Rate(PIDInstance* pid)
{
    if ((pid->err * pid->iout) > 0.0f)
    {
        if (fabsf(pid->err) <= pid->coef_b)
        {
            return;
        }

        if (fabsf(pid->err) <= (pid->coef_a + pid->coef_b))
        {
            pid->iterm *= (pid->coef_a - fabsf(pid->err) + pid->coef_b) / pid->coef_a;
        } else
        {
            pid->iterm = 0.0f;
        }
    }
}

/**
 * @brief   执行积分限幅
 * @param   pid PID 实例指针
 */
static void PID_Integral_Limit(PIDInstance* pid)
{
    float temp_output = pid->pout + pid->iout + pid->dout;
    float temp_iout = pid->iout + pid->iterm;

    if (fabsf(temp_output) > pid->max_out)
    {
        if ((pid->err * pid->iout) > 0.0f)
        {
            pid->iterm = 0.0f;
        }
    }

    if (temp_iout > pid->integral_limit)
    {
        pid->iterm = 0.0f;
        pid->iout = pid->integral_limit;
    }

    if (temp_iout < (-pid->integral_limit))
    {
        pid->iterm = 0.0f;
        pid->iout = -pid->integral_limit;
    }
}

/**
 * @brief   执行微分先行
 * @param   pid PID 实例指针
 */
static void PID_Derivative_On_Measurement(PIDInstance* pid)
{
    pid->dout = pid->kd * (pid->last_measure - pid->measure) / pid->dt;
}

/**
 * @brief   执行比例先行
 * @param   pid PID 实例指针
 */
static void PID_Proportional_On_Measurement(PIDInstance* pid)
{
    pid->pout = -pid->kp * (pid->measure - pid->last_measure);
}

/**
 * @brief   执行微分滤波
 * @param   pid PID 实例指针
 */
static void PID_Derivative_Filter(PIDInstance* pid)
{
    pid->dout = pid->dout * pid->dt / (pid->derivative_lpf_rc + pid->dt) + pid->last_dout * pid->derivative_lpf_rc / (pid->derivative_lpf_rc + pid->dt);
}

/**
 * @brief   执行输出滤波
 * @param   pid PID 实例指针
 */
static void PID_Output_Filter(PIDInstance* pid)
{
    pid->out = pid->out * pid->dt / (pid->output_lpf_rc + pid->dt) + pid->last_out * pid->output_lpf_rc / (pid->output_lpf_rc + pid->dt);
}

/**
 * @brief   执行输出限幅
 * @param   pid PID 实例指针
 */
static void PID_Output_Limit(PIDInstance* pid)
{
    if (pid->out > pid->max_out)
    {
        pid->out = pid->max_out;
    }

    if (pid->out < (-pid->max_out))
    {
        pid->out = -pid->max_out;
    }
}

/**
 * @brief   执行错误处理
 * @param   pid PID 实例指针
 */
static void PID_Error_Handle(PIDInstance* pid)
{
    if ((fabsf(pid->out) < (pid->max_out * 0.001f)) || (fabsf(pid->ref) < 0.0001f))
    {
        return;
    }

    if ((fabsf(pid->ref - pid->measure) / fabsf(pid->ref)) > 0.95f)
    {
        pid->error_handler.error_count++;
    } else
    {
        pid->error_handler.error_count = 0U;
    }

    if (pid->error_handler.error_count > 500U)
    {
        pid->error_handler.error_type = PID_MOTOR_BLOCKED_ERROR;
    }
}

/**
 * @brief   初始化 PID 实例
 * @param   pid PID 实例指针
 * @param   config PID 初始化配置单
 */
void PID_Init(PIDInstance* pid, PID_Init_Config_s* config)
{
    if ((pid == 0) || (config == 0))
    {
        return;
    }

    memset(pid, 0, sizeof(PIDInstance));

    pid->kp = config->kp;
    pid->ki = config->ki;
    pid->kd = config->kd;
    pid->max_out = config->max_out;
    pid->deadband = config->deadband;

    pid->improve = config->improve;
    pid->integral_limit = config->integral_limit;
    pid->coef_a = config->coef_a;
    pid->coef_b = config->coef_b;
    pid->output_lpf_rc = config->output_lpf_rc;
    pid->derivative_lpf_rc = config->derivative_lpf_rc;

    pid->last_calculate_us = BSP_Time_Get_Us();
}

/**
 * @brief   清零 PID 运行状态
 * @param   pid PID 实例指针
 */
void PID_Reset(PIDInstance* pid)
{
    PID_Init_Config_s config = {0};

    if (pid == 0)
    {
        return;
    }

    config.kp = pid->kp;
    config.ki = pid->ki;
    config.kd = pid->kd;
    config.max_out = pid->max_out;
    config.deadband = pid->deadband;
    config.improve = pid->improve;
    config.integral_limit = pid->integral_limit;
    config.coef_a = pid->coef_a;
    config.coef_b = pid->coef_b;
    config.output_lpf_rc = pid->output_lpf_rc;
    config.derivative_lpf_rc = pid->derivative_lpf_rc;

    PID_Init(pid, &config);
}

/**
 * @brief   计算 PID 输出
 * @param   pid PID 实例指针
 * @param   measure 当前反馈值
 * @param   ref 当前设定值
 * @retval  返回本次 PID 输出
 */
float PID_Calculate(PIDInstance* pid, float measure, float ref)
{
    uint64_t current_calculate_us = 0U;

    if (pid == 0)
    {
        return 0.0f;
    }

    current_calculate_us = BSP_Time_Get_Us();

    if ((pid->improve & PID_ERROR_HANDLE) != 0U)
    {
        PID_Error_Handle(pid);
    }

    if (current_calculate_us > pid->last_calculate_us)
    {
        pid->dt =
            (float)(current_calculate_us - pid->last_calculate_us) * 0.000001f;
    } else
    {
        pid->dt = 0.0f;
    }
    pid->last_calculate_us = current_calculate_us;

    if (pid->dt <= 0.0f)
    {
        pid->dt = 0.001f;
    }

    pid->measure = measure;
    pid->ref = ref;
    pid->err = pid->ref - pid->measure;

    if (fabsf(pid->err) > pid->deadband)
    {
        pid->pout = pid->kp * pid->err;
        pid->iterm = pid->ki * pid->err * pid->dt;
        pid->dout = pid->kd * (pid->err - pid->last_err) / pid->dt;
        pid->iout += pid->iterm;

        if ((pid->improve & PID_TRAPEZOID_INTEGRAL) != 0U)
        {
            PID_Trapezoid_Integral(pid);
        }

        if ((pid->improve & PID_CHANGING_INTEGRATION_RATE) != 0U)
        {
            PID_Changing_Integration_Rate(pid);
        }

        if ((pid->improve & PID_DERIVATIVE_ON_MEASUREMENT) != 0U)
        {
            PID_Derivative_On_Measurement(pid);
        }

        if ((pid->improve & PID_PROPORTIONAL_ON_MEASUREMENT) != 0U)
        {
            PID_Proportional_On_Measurement(pid);
        }

        if ((pid->improve & PID_DERIVATIVE_FILTER) != 0U)
        {
            PID_Derivative_Filter(pid);
        }

        if ((pid->improve & PID_INTEGRAL_LIMIT) != 0U)
        {
            PID_Integral_Limit(pid);
        }

        pid->out = pid->pout + pid->iout + pid->dout;

        if ((pid->improve & PID_OUTPUT_FILTER) != 0U)
        {
            PID_Output_Filter(pid);
        }

        PID_Output_Limit(pid);
    } else
    {
        pid->out = 0.0f;
        pid->iterm = 0.0f;
    }

    pid->last_measure = pid->measure;
    pid->last_out = pid->out;
    pid->last_dout = pid->dout;
    pid->last_err = pid->err;
    pid->last_iterm = pid->iterm;

    return pid->out;
}
