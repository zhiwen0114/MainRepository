//
// Created by YZW on 2026/8/4.
//

#ifndef GM6020_PID_FS16X_SBUS_H
#define GM6020_PID_FS16X_SBUS_H
#include "main.h"

#include <stdbool.h>
#include <stdint.h>

#define FS16X_SBUS_FRAME_LENGTH 25U
#define FS16X_SBUS_FRAME_DATA_OFFSET 1U
#define FS16X_SBUS_FRAME_FLAGS_INDEX 23U
#define FS16X_SBUS_FRAME_END_INDEX 24U

#define FS16X_SBUS_FRAME_HEAD 0x0FU
#define FS16X_SBUS_FRAME_END 0x00U

/*
 * byte 23 中的状态标志。
 * 只要任意一个标志出现，就拒绝当前帧。
 */
#define FS16X_SBUS_FLAG_FRAME_LOST 0x04U
#define FS16X_SBUS_FLAG_FAIL_SAFE 0x08U
#define FS16X_SBUS_INVALID_FLAGS (FS16X_SBUS_FLAG_FRAME_LOST | FS16X_SBUS_FLAG_FAIL_SAFE)

#define FS16X_SBUS_CHANNEL_COUNT 16U
#define FS16X_SBUS_CHANNEL_MIN 240U
#define FS16X_SBUS_CHANNEL_CENTER 1024U
#define FS16X_SBUS_CHANNEL_MAX 1807U
#define FS16X_SBUS_CHANNEL_DEADZONE 50
/* 摇杆有符号输出的最大绝对值。 */
#define FS16X_SBUS_JOYSTICK_LIMIT 660.0F

//当前实际使用的通道
#define FS16X_SBUS_USED_CHANNEL_COUNT 10U
#define FS16X_SBUS_ANALOG_CHANNEL_COUNT 4U
#define FS16X_SBUS_SWITCH_COUNT 4U
#define FS16X_SBUS_SWITCH_POSITION_LOW 0U
#define FS16X_SBUS_SWITCH_POSITION_MIDDLE 1U
#define FS16X_SBUS_SWITCH_POSITION_HIGH 2U

#define FS16X_SBUS_CHANNEL_URA 4U
#define FS16X_SBUS_CHANNEL_URB 5U
#define FS16X_SBUS_CHANNEL_SWA 6U
#define FS16X_SBUS_CHANNEL_SWB 7U
#define FS16X_SBUS_CHANNEL_SWC 8U
#define FS16X_SBUS_CHANNEL_SWD 9U

#define FS16X_SBUS_OFFLINE_TIMEOUT_MS 140U

/**
 * @brief FS16X SBUS 最终数据快照。
 *
 * channel_raw 保存原始 SBUS 数值；
 * joystick 保存前四个摇杆的浮点有符号映射值；
 * switch_position 保存四个拨杆的归一化值。
 */
typedef struct
{
    /* 通道 1~10 的原始值。 */
    uint16_t channel_raw[FS16X_SBUS_USED_CHANNEL_COUNT];

    /*
     * 前四个摇杆的有符号值。
     * joystick[0]~[3] 对应物理通道 1~4，
     * 最终范围为 -660.0F~+660.0F。
     */
    float joystick[FS16X_SBUS_ANALOG_CHANNEL_COUNT];

    /*
     * 四个拨杆的归一化值。
     * 通道 7、8、10 为 0/2；
     * 通道 9 为 0/1/2。
     */
    uint8_t switch_position[FS16X_SBUS_SWITCH_COUNT];

    uint8_t last_flags;
    uint16_t last_received_length;

    uint32_t last_update_ms;
    uint32_t valid_frame_count;
    uint32_t invalid_frame_count;

} FS16X_SBUS_Data_t;

HAL_StatusTypeDef FS16X_SBUS_Init(UART_HandleTypeDef *huart);
bool FS16X_SBUS_Read(FS16X_SBUS_Data_t *output);

#endif //GM6020_PID_FS16X_SBUS_H
