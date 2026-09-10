/**
 ******************************************************************************
 * @file    program_selector.h
 * @author  Xun Wei
 * @brief   七项应用程序选择器接口声明
 * @note    本模块只管理0..6程序编号，不访问按键、OLED或具体业务程序。
 ******************************************************************************
 */

#ifndef PROGRAM_SELECTOR_H
#define PROGRAM_SELECTOR_H

#include <stdbool.h>
#include <stdint.h>

/** @brief 可选择的程序总数，对应编号0..6 */
#define PROGRAM_SELECTOR_COUNT (7U)

/**
 * @brief 程序选择器运行实例
 */
typedef struct
{
    uint8_t selected_program; /**< 当前程序编号，范围0..6 */
} ProgramSelector;

/**
 * @brief 初始化程序选择器
 * @param instance 调用者持有的实例，不允许为空
 * @param initialProgram 初始程序编号；超出0..6时使用程序0
 */
void ProgramSelector_Init(ProgramSelector *instance, uint8_t initialProgram);

/**
 * @brief 尝试切换到下一个程序编号
 * @param instance 已初始化的实例，不允许为空
 * @param selectionAllowed true表示当前允许切换，false表示保持原程序
 * @retval true 已切换到下一个程序
 * @retval false 实例为空或当前禁止切换
 */
bool ProgramSelector_Next(ProgramSelector *instance, bool selectionAllowed);

/**
 * @brief 获取当前程序编号
 * @param instance 程序选择器实例，允许为空
 * @return 当前程序编号；instance为空时返回程序0
 */
uint8_t ProgramSelector_Get(const ProgramSelector *instance);

#endif
