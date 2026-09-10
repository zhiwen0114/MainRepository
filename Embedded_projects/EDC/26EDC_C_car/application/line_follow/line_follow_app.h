/**
 ******************************************************************************
 * @file    line_follow_app.h
 * @author  Xun Wei
 * @brief   最简循迹应用接口声明
 * @note    本文件属于application层，组合红外传感器、循迹控制器和电机输出。
 ******************************************************************************
 */

#ifndef LINE_FOLLOW_APP_H
#define LINE_FOLLOW_APP_H

#include "line_follow_controller.h"

#include <stdbool.h>

/**
 * @brief 初始化最简循迹应用
 * @retval true 控制器初始化完成
 * @retval false 控制器初始化失败
 * @note   应在底层外设初始化完成后调用一次。
 */
bool LineFollowApp_Init(void);

/**
 * @brief 开始新一圈循迹并清除终点停车锁定
 * @note 仅在用户按键从停车切换到运行后调用一次。
 */
void LineFollowApp_Start(void);

/**
 * @brief 设置本圈终点减速阶段的基础与转向限制
 * @param maximumBasePwm 基础PWM上限
 * @param basePwmSlewStep 本阶段每10 ms基础PWM允许的最大变化量
 * @param maximumTurnBaseRatio 转向PWM上限占当前基础PWM的比例
 * @param turnPwmSlewStep 本阶段每10 ms转向PWM允许的最大变化量
 * @note 所有限制在下一次LineFollowApp_Start时自动清除。
 */
void LineFollowApp_SetApproachLimits(
    float maximumBasePwm,
    float basePwmSlewStep,
    float maximumTurnBaseRatio,
    float turnPwmSlewStep);

/**
 * @brief 采样红外并执行一次循迹控制
 * @retval true 本周期取得有效连续黑线并已输出PWM
 * @retval false 通信失败或图案无效，左右电机已立即停车
 * @note   本函数应每10 ms调用一次；仅接受单段连续黑线。
 */
bool LineFollowApp_Update(void);

/**
 * @brief 程序0专用的仅人工按键停车循迹更新
 * @param stopConditionDetected 返回本周期是否遇到原本会停车的条件，允许为空
 * @note 有效线路正常循迹，横线按零偏差直行；通信错误、丢线或不连续图案
 *       保持上一周期电机输出。本函数本身绝不执行停车或主动制动。
 */
void LineFollowApp_UpdateManualStopOnly(bool *stopConditionDetected);

/**
 * @brief 立即停车并清除PWM斜坡状态
 * @note   停车模式下每个控制周期调用，防止再次启动时沿用旧输出。
 */
void LineFollowApp_Stop(void);

/**
 * @brief 查询本圈是否已经在终点横线锁定停车
 * @retval true 已到达终点
 * @retval false 本圈尚未完成
 */
bool LineFollowApp_IsFinished(void);

/**
 * @brief 获取最近一次循迹控制输出
 * @param output 调用者持有的输出结构指针，允许为空
 * @note   调试期接口，用于VOFA观察误差、基础PWM和左右输出；
 *         参数收敛后应改为内部诊断接口。
 */
void LineFollowApp_GetOutput(LineFollowController_Output_s *output);

#endif
