#ifndef BSP_EMM_STEPPER_H
#define BSP_EMM_STEPPER_H

#include "emm_stepper_protocol.h"

#include <stdbool.h>
#include <stdint.h>

/** @brief 使用硬件UART1发送串口模式使能命令。 */
bool BspEmmStepper_SetEnabled(uint8_t address, bool enabled);

/** @brief 使用硬件UART1发送连续转动命令。 */
bool BspEmmStepper_Run(uint8_t address,
                       EmmStepper_Direction_e direction,
                       uint8_t speed_level);

/** @brief 使用硬件UART1发送停止命令。 */
bool BspEmmStepper_Stop(uint8_t address);

/** @brief 使用硬件UART1发送相对脉冲位置运动命令。 */
bool BspEmmStepper_Move(uint8_t address,
                        EmmStepper_Direction_e direction,
                        uint8_t speed_level,
                        uint16_t pulse_count);

/** @brief 发送一条读取命令，调用者再按参数类型接收2、3或5字节应答。 */
bool BspEmmStepper_Request(uint8_t address,
                           EmmStepper_ReadCommand_e command);

/**
 * @brief 在有限轮询时间内接收指定长度的UART2应答。
 * @note 本函数不会无限等待，超时会返回false，避免滚球控制循环被串口卡死。
 */
bool BspEmmStepper_Receive(uint8_t *data,
                           uint8_t length,
                           uint32_t timeout_loops_per_byte);

/** @brief 清空UART2中尚未处理的旧应答，开始新事务前可调用。 */
void BspEmmStepper_ClearReceive(void);

#endif
