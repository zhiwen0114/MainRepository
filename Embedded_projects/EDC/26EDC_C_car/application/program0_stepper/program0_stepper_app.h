#ifndef PROGRAM0_STEPPER_APP_H
#define PROGRAM0_STEPPER_APP_H

#include <stdbool.h>
#include <stdint.h>

/** @brief 程序0步进电机台架测试所处阶段。 */
typedef enum {
    PROGRAM0_STEPPER_STAGE_IDLE = 0U,
    PROGRAM0_STEPPER_STAGE_ENABLE = 1U,
    PROGRAM0_STEPPER_STAGE_MOVE = 2U,
    PROGRAM0_STEPPER_STAGE_ACTIVE = 3U,
    PROGRAM0_STEPPER_STAGE_ERROR = 4U,
    PROGRAM0_STEPPER_STAGE_STOPPED = 5U
} Program0StepperStage_e;

/** @brief OLED和VOFA需要的程序0测试状态。 */
typedef struct {
    Program0StepperStage_e stage;
    uint8_t ack_state; /* 0表示尚无应答，1表示正确，2表示发送或应答失败。 */
    uint8_t running;
    int32_t position_pulses; /* 以平衡点为0，上升为正、下降为负，范围-700..700。 */
} Program0StepperStatus_s;

/** @brief 初始化程序0，不发送任何电机命令。 */
void Program0StepperApp_Init(void);

/** @brief Key2启动时保持当前位置并发送驱动器使能命令。 */
void Program0StepperApp_Start(void);

/** @brief 推进一次使能或Key4请求的向下运动，返回false表示通信失败。 */
bool Program0StepperApp_Update(void);

/**
 * @brief 请求水管向下移动一次100脉冲测试行程
 * @retval true 当前可运动且未超过-700脉冲软件下限
 * @retval false 未运行、驱动器等待中或已经到达软件下限
 */
bool Program0StepperApp_RequestDownStep(void);

/**
 * @brief 请求水管向上移动一次100脉冲测试行程
 * @retval true 当前可运动且未超过+700脉冲软件上限
 * @retval false 未运行、驱动器等待中或已经到达软件上限
 */
bool Program0StepperApp_RequestUpStep(void);

/** @brief Key2停车时发送一次F7停止命令，重复调用不会重复发送。 */
void Program0StepperApp_Stop(void);

/** @brief 获取当前阶段、应答结果和运行状态。 */
void Program0StepperApp_GetStatus(Program0StepperStatus_s *status);

#endif
