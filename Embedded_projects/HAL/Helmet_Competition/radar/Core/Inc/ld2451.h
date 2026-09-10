#ifndef __LD2451_H
#define __LD2451_H

#include "main.h"
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include "usart.h"
/* 缓冲区大小 */
#define UART_BUFFER_SIZE     512

/* 目标信息结构体 - 每个目标5字节 */
typedef struct {
    int8_t   angle;          // 实际角度值（度），上报值-0x80
    uint8_t  distance;       // 距离（米），0-100
    uint8_t  speed_dir;      // 速度方向：0x00远离，0x01靠近
    uint8_t  speed;          // 速度值（km/h），0-120
    uint8_t  snr;            // 信噪比
} LD2451_TargetInfo_t;

/* 雷达数据结构体 */
typedef struct {
    uint8_t               target_num;     // 目标数量
	uint8_t               alarm;          // 报警信息 0x01有靠近目标（后续改成距离小于等于10m时0x10仅发光提醒后方，<=5则0x20发光并告知骑行者，超过40km0x30，距离大于10m速度在0-40则15-30对应10-40km速度超过则0x40均告知骑行者后方车辆过快及避让方向）
    LD2451_TargetInfo_t   targets[10];    // 最多10个目标
    uint8_t               frame_valid;    // 帧有效标志
} LD2451_RadarData_t;

/* 初始化函数 - 传入串口句柄 */
void LD2451_Init(UART_HandleTypeDef *huart);

/* 配置雷达参数（可选） */
void LD2451_ConfigRadar(void);

/* 获取最新雷达数据（非阻塞） */
uint8_t LD2451_GetRadarData(LD2451_RadarData_t *output);

/* 发送自定义命令（供外部调用） */
void LD2451_SendCommand(uint16_t cmd_word, uint8_t* cmd_value, uint8_t value_len);

/* 使能/结束配置模式 */
void LD2451_EnableConfig(void);
void LD2451_EndConfig(void);

/* 设置检测参数 */
void LD2451_SetDetectParam(uint8_t max_distance, uint8_t direction, 
                            uint8_t min_speed, uint8_t delay_time);

/* 设置灵敏度 */
void LD2451_SetSensitivity(uint8_t trigger_count, uint8_t snr_threshold);

/* 需要在串口空闲中断回调中调用的函数 */
void LD2451_RxIdleCallback(void);

/* 需要在串口错误回调中调用的函数 */
void LD2451_RxErrorCallback(void);

#endif /* __LD2451_H */