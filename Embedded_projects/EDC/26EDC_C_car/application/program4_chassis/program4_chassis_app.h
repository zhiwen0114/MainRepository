#ifndef PROGRAM4_CHASSIS_APP_H
#define PROGRAM4_CHASSIS_APP_H

#include <stdbool.h>
#include <stdint.h>

/* 程序4和5共用的底盘状态，字段沿用现有VOFA接口以避免修改显示层。 */
typedef struct {
    uint32_t stage_distance_count; /* 本次运行左右编码器绝对增量之和。 */
    uint8_t stage_number;          /* 1表示第一圈，2表示过线后的追加路段。 */
    uint8_t stage_count;           /* 当前共有整圈、追加路段两个阶段。 */
    uint8_t command_pwm;           /* 当前基础PWM，不包含循迹差速量。 */
    uint8_t running;               /* 1表示程序4或5正在运行。 */
    uint8_t finished;              /* 1表示追加路程完成并已自动停车。 */
} Program4ChassisApp_Status_s;

/* 初始化程序4状态并确保电机停止。 */
void Program4ChassisApp_Init(void);

/* Key2启动程序4或5时调用，从起点重新累计圈数和编码器路程。 */
void Program4ChassisApp_Start(void);

/*
 * 每10 ms调用一次：更新路程并使用第二题同款PD转向和低速基础PWM循迹。
 * 完成一圈后继续5250计数并自动停车；Key2仍可在途中人工停止。
 */
bool Program4ChassisApp_Update(int32_t left_encoder_delta,
                               int32_t right_encoder_delta);

/* 人工停止或自动完成时立即把两轮PWM置零。 */
void Program4ChassisApp_Stop(void);

/* 获取OLED或VOFA需要的当前运行状态。 */
void Program4ChassisApp_GetStatus(Program4ChassisApp_Status_s *status);

#endif
