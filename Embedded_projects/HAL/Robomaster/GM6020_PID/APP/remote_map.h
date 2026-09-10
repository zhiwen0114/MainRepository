//
// Created by YZW on 2026/7/28.
//

#ifndef GM6020_PID_REMOTE_MAP_H
#define GM6020_PID_REMOTE_MAP_H

#define REMOTE_DEADZONE_RAW       20U
#define REMOTE_MAX_SPEED_RAD_S    20.0F

#include "main.h"
#include "DBUS_2.h"
#include <stdint.h>
/**
 * @brief 将DR16摇杆原始值转换为[-1, 1]的有符号控制量。
 *
 */
float JoystickToVelocity(uint16_t channel_raw,
                        float max_velocity_rad_s);


#endif //GM6020_PID_REMOTE_MAP_H

