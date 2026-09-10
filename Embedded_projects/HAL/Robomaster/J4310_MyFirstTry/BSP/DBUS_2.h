//
// Created by YZW on 2026/7/27.
//

#ifndef J4340_MYFIRSTTRY_DBUS_H
#define J4340_MYFIRSTTRY_DBUS_H

#include "main.h"

/* 4 个摇杆通道加 1 个拨轮通道。 */
#define DR16_CHANNEL_COUNT           5U

/* DR16 通道的理论原始值范围和中位值。 */
#define DR16_CHANNEL_RAW_MIN         364U
#define DR16_CHANNEL_RAW_MID         1024U
#define DR16_CHANNEL_RAW_MAX         1684U

#define DR16_OFFLINE_TIMEOUT_MS      50U


/**
 * @brief DR16 三挡开关状态。
 *
 * 数值来自 DBUS 协议，不建议直接使用数字 1、2、3 判断。
 */
typedef enum
{
    DR16_SWITCH_INVALID = 0U,
    DR16_SWITCH_UP      = 1U,
    DR16_SWITCH_DOWN    = 2U,
    DR16_SWITCH_MIDDLE  = 3U
} DR16_SwitchPosition_t;

/**
 * @brief DT7 键盘字段的位掩码。
 *
 * 多个按键可以同时按下，因此 keyboard 必须使用按位与进行判断。
 * 例如：(data.keyboard & DR16_KEY_W) != 0U。
 */
/* ----------------------- PC Key Definition-------------------------------- */
#define KEY_PRESSED_OFFSET_W ((uint16_t)0x01<<0)
#define KEY_PRESSED_OFFSET_S ((uint16_t)0x01<<1)
#define KEY_PRESSED_OFFSET_A ((uint16_t)0x01<<2)
#define KEY_PRESSED_OFFSET_D ((uint16_t)0x01<<3)
#define KEY_PRESSED_OFFSET_Q ((uint16_t)0x01<<4)
#define KEY_PRESSED_OFFSET_E ((uint16_t)0x01<<5)
#define KEY_PRESSED_OFFSET_SHIFT ((uint16_t)0x01<<6)
#define KEY_PRESSED_OFFSET_CTRL ((uint16_t)0x01<<7)

#define RC_FRAME_LENGTH 18u

/**
 * @brief 遥控器鼠标数据。
 *
 * x、y、z 是有符号相对移动量；left、right 为按键状态，
 * 0 表示松开，1 表示按下。
 */
typedef struct
{
    int16_t x;
    int16_t y;
    int16_t z;
    uint8_t left;
    uint8_t right;
} DR16_Mouse_t;


/**
 * @brief 一份完整、可供主循环读取的 DR16 数据快照。
 */
typedef struct
{
    uint16_t channel[DR16_CHANNEL_COUNT];

    DR16_SwitchPosition_t switch_left;
    DR16_SwitchPosition_t switch_right;

    DR16_Mouse_t mouse;

    //8位键盘按键
    uint8_t Keyboard;

    /* 最近一次合法帧到达时的 HAL 毫秒时刻。 */
    uint32_t last_update_ms;

    /* 接收诊断计数。 */
    uint32_t valid_frame_count;
    uint32_t invalid_frame_count;

}DR16_Data_t;

/**
 * @brief 启动 UART 空闲事件 DMA 接收。
 * @param huart 用于接收 DBUS 的串口句柄，本工程传入 &huart5。
 * @return HAL_OK 表示启动成功，其他值表示启动失败。
 */
HAL_StatusTypeDef DR16_Init(UART_HandleTypeDef *huart);

/**
 * @brief 处理 HAL 串口空闲接收事件。
 *
 * 后续会在 HAL_UARTEx_RxEventCallback() 中调用此函数。
 */
void DR16_HandleRxEvent(UART_HandleTypeDef *huart,
                        uint16_t received_length);

/**
 * @brief 取得一份一致的数据快照。
 * @param output 用于保存快照的地址，不能为 NULL。
 * @return true 表示已有合法数据且遥控器在线，false 表示离线或参数错误。
 */
bool DR16_Read(DR16_Data_t *output);


#endif //J4340_MYFIRSTTRY_DBUS_H