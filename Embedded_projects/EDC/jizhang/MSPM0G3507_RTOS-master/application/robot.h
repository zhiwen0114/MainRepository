/**
 ******************************************************************************
 * @file    robot.h
 * @author  Xun Wei
 * @brief   机器人应用初始化接口声明
 * @note    本文件只声明机器人应用初始化入口。
 ******************************************************************************
 */

#ifndef ROBOT_H
#define ROBOT_H

#include "robot_task.h"

/**
 * @brief  初始化机器人应用
 * @note   本函数不自动注册临时UART设备；正式UART设备应由对应业务module按需初始化。
 */
void Robot_Init(void);

#endif /* ROBOT_H */
