/**
 ******************************************************************************
 * @file    line_follow_app.c
 * @author  Xun Wei
 * @brief   最简循迹应用实现
 ******************************************************************************
 */

#include "line_follow_app.h"

#include "Trace.h"
#include "line_follow_profiles.h"
#include "line_follow_course.h"
#include "motor.h"

#include <stddef.h>
#include <stdint.h>

/** @brief 循迹控制器的固定运行实例 */
static LineFollowController lineFollowController;

/** @brief 单圈起点离开和终点停车锁定实例 */
static LineFollowCourse lineFollowCourse;

/** @brief 调试期变量，保存最近一次控制输出以供VOFA观察 */
static LineFollowController_Output_s lineFollowOutput;

bool LineFollowApp_Init(void)
{
    /* 第二题始终使用已通过实车验证的独立配置。 */
    bool initialized = LineFollowController_Init(
        &lineFollowController,
        LineFollowProfiles_GetQuestion2());

    LineFollowCourse_Start(&lineFollowCourse);
    return initialized;
}

void LineFollowApp_Start(void)
{
    /* 新一圈恢复正常速度，同时清除上一次控制器斜坡和微分历史。 */
    LineFollowController_ClearApproachLimits(&lineFollowController);
    LineFollowController_Reset(&lineFollowController);
    LineFollowCourse_Start(&lineFollowCourse);
}

void LineFollowApp_SetApproachLimits(
    float maximumBasePwm,
    float basePwmSlewStep,
    float maximumTurnBaseRatio,
    float turnPwmSlewStep)
{
    /* 终点阶段同时收窄基础速度和转向差速，正常循迹参数保持不变。 */
    LineFollowController_SetApproachLimits(
        &lineFollowController,
        maximumBasePwm,
        basePwmSlewStep,
        maximumTurnBaseRatio,
        turnPwmSlewStep);
}

bool LineFollowApp_Update(void)
{
    LineFollowCourse_Action_e action;
    Trace_Result_s traceResult;

    /* 任何通信错误或非单段黑线都立即停车，不复用旧传感器数据。 */
    if (!Trace_Update()) {
        LineFollowApp_Stop();
        return false;
    }

    Trace_GetLastResult(&traceResult);
    action = LineFollowCourse_Update(
        &lineFollowCourse,
        traceResult.active_count,
        traceResult.status == TRACE_LINE_STATUS_VALID);
    if (action == LINE_FOLLOW_COURSE_ACTION_STOP) {
        LineFollowApp_Stop();
        if (LineFollowCourse_IsFinished(&lineFollowCourse)) {
            /* 只有终点锁定使用TB6612主动制动，其他停车路径保持原行为。 */
            motor_Brake_All();
        }
        return false;
    }

    /* 起点全黑没有可用位置，按零误差生成左右相同PWM直行驶离。 */
    (void)LineFollowController_Update(
        &lineFollowController,
        (action == LINE_FOLLOW_COURSE_ACTION_FOLLOW) ? traceResult.position : 0.0f,
        1U,
        &lineFollowOutput);

    /* 控制器已将PWM限制在0..99，直接交给左右电机底层。 */
    motor_Set_Left((int8_t)lineFollowOutput.left_pwm);
    motor_Set_Right((int8_t)lineFollowOutput.right_pwm);
    return true;
}

void LineFollowApp_UpdateManualStopOnly(bool *stopConditionDetected)
{
    Trace_Result_s traceResult;
    bool outputUpdated = false;
    bool stopDetected = false;

    /*
     * 程序0只允许人工运行按键停车。红外通信失败时没有可信的新位置，因此保持
     * 上一周期的电机输出，不调用LineFollowApp_Stop，也不改写控制器历史。
     */
    if (!Trace_Update()) {
        stopDetected = true;
    } else {
        Trace_GetLastResult(&traceResult);
        if (traceResult.status == TRACE_LINE_STATUS_VALID) {
            /* 普通单段黑线仍使用与程序2完全相同的循迹控制参数。 */
            (void)LineFollowController_Update(
                &lineFollowController,
                traceResult.position,
                1U,
                &lineFollowOutput);
            outputUpdated = true;
        } else if (traceResult.status == TRACE_LINE_STATUS_ALL_BLACK) {
            /* 横线原本会触发终点停车；程序0忽略停车并以零偏差直行通过。 */
            stopDetected = true;
            (void)LineFollowController_Update(
                &lineFollowController,
                0.0f,
                1U,
                &lineFollowOutput);
            outputUpdated = true;
        } else {
            /* 丢线或不连续图案无法可靠计算方向，仅锁存告警并保持旧输出。 */
            stopDetected = true;
        }
    }

    /* 只有本周期取得了可用位置或横线时才重写PWM；异常时硬件保持旧值。 */
    if (outputUpdated) {
        motor_Set_Left((int8_t)lineFollowOutput.left_pwm);
        motor_Set_Right((int8_t)lineFollowOutput.right_pwm);
    }

    if (stopConditionDetected != NULL) {
        *stopConditionDetected = stopDetected;
    }
}

void LineFollowApp_Stop(void)
{
    /* 无效线路必须绕过斜坡立即清零，下次启动再从0平稳上升。 */
    (void)LineFollowController_Update(
        &lineFollowController,
        0.0f,
        0U,
        &lineFollowOutput);
    motor_Set_Left(0);
    motor_Set_Right(0);
}

bool LineFollowApp_IsFinished(void)
{
    return LineFollowCourse_IsFinished(&lineFollowCourse);
}

void LineFollowApp_GetOutput(LineFollowController_Output_s *output)
{
    if (output != NULL) {
        *output = lineFollowOutput;
    }
}
