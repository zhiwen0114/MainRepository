#ifndef EMM_STEPPER_PROTOCOL_H
#define EMM_STEPPER_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

/** @brief Emm V3.6驱动板支持的串口地址范围。 */
#define EMM_STEPPER_ADDRESS_MIN       (0xE0U)
#define EMM_STEPPER_ADDRESS_MAX       (0xE9U)

/** @brief 协议最长命令为地址、命令、方向速度和两字节脉冲数，共5字节。 */
#define EMM_STEPPER_MAX_FRAME_LENGTH  (5U)

/** @brief Emm串口控制方向，最终编码在方向速度字节的最高位。 */
typedef enum {
    EMM_STEPPER_DIRECTION_FORWARD = 0U,
    EMM_STEPPER_DIRECTION_REVERSE = 1U
} EmmStepper_Direction_e;

/** @brief 手册中可由串口读取的参数命令。 */
typedef enum {
    EMM_STEPPER_READ_ENCODER = 0x30U,
    EMM_STEPPER_READ_INPUT_PULSES = 0x33U,
    EMM_STEPPER_READ_REAL_POSITION = 0x36U,
    EMM_STEPPER_READ_POSITION_ERROR = 0x39U,
    EMM_STEPPER_READ_ENABLE_STATE = 0x3AU,
    EMM_STEPPER_READ_STALL_FLAG = 0x3EU
} EmmStepper_ReadCommand_e;

/** @brief 一条已组装完成、可以直接交给UART发送的协议帧。 */
typedef struct {
    uint8_t data[EMM_STEPPER_MAX_FRAME_LENGTH];
    uint8_t length;
} EmmStepper_Frame_s;

/** @brief 组装串口模式下的使能或关闭命令。 */
bool EmmStepperProtocol_BuildEnable(uint8_t address,
                                    bool enabled,
                                    EmmStepper_Frame_s *frame);

/** @brief 组装指定方向和0..127速度档位的连续转动命令。 */
bool EmmStepperProtocol_BuildRun(uint8_t address,
                                 EmmStepper_Direction_e direction,
                                 uint8_t speed_level,
                                 EmmStepper_Frame_s *frame);

/** @brief 组装立即停止连续转动的命令。 */
bool EmmStepperProtocol_BuildStop(uint8_t address,
                                  EmmStepper_Frame_s *frame);

/** @brief 组装指定方向、速度档位和相对脉冲数的位置运动命令。 */
bool EmmStepperProtocol_BuildMove(uint8_t address,
                                  EmmStepper_Direction_e direction,
                                  uint8_t speed_level,
                                  uint16_t pulse_count,
                                  EmmStepper_Frame_s *frame);

/** @brief 组装读取编码器、位置、误差、使能或堵转状态的命令。 */
bool EmmStepperProtocol_BuildRead(uint8_t address,
                                  EmmStepper_ReadCommand_e command,
                                  EmmStepper_Frame_s *frame);

/** @brief 解析地址加1字节数据的应答，例如使能状态或堵转标志。 */
bool EmmStepperProtocol_ParseU8(uint8_t address,
                                const uint8_t *response,
                                uint8_t length,
                                uint8_t *value);

/** @brief 解析地址加大端uint16_t数据的应答，例如单圈编码器值。 */
bool EmmStepperProtocol_ParseU16(uint8_t address,
                                 const uint8_t *response,
                                 uint8_t length,
                                 uint16_t *value);

/** @brief 解析地址加大端int16_t数据的应答，例如位置角度误差。 */
bool EmmStepperProtocol_ParseI16(uint8_t address,
                                 const uint8_t *response,
                                 uint8_t length,
                                 int16_t *value);

/** @brief 解析地址加大端int32_t数据的应答，例如实时位置和累计脉冲数。 */
bool EmmStepperProtocol_ParseI32(uint8_t address,
                                 const uint8_t *response,
                                 uint8_t length,
                                 int32_t *value);

#endif
