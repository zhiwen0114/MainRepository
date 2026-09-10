#include "emm_stepper_protocol.h"

#include <stddef.h>

#define EMM_STEPPER_COMMAND_ENABLE  (0xF3U)
#define EMM_STEPPER_COMMAND_RUN     (0xF6U)
#define EMM_STEPPER_COMMAND_STOP    (0xF7U)
#define EMM_STEPPER_COMMAND_MOVE    (0xFDU)
#define EMM_STEPPER_DIRECTION_BIT   (0x80U)
#define EMM_STEPPER_SPEED_MASK      (0x7FU)

static bool EmmStepperProtocol_IsAddressValid(uint8_t address)
{
    return (address >= EMM_STEPPER_ADDRESS_MIN) &&
           (address <= EMM_STEPPER_ADDRESS_MAX);
}

static bool EmmStepperProtocol_IsDirectionValid(
    EmmStepper_Direction_e direction)
{
    return (direction == EMM_STEPPER_DIRECTION_FORWARD) ||
           (direction == EMM_STEPPER_DIRECTION_REVERSE);
}

static uint8_t EmmStepperProtocol_EncodeDirectionSpeed(
    EmmStepper_Direction_e direction,
    uint8_t speed_level)
{
    uint8_t direction_bit =
        (direction == EMM_STEPPER_DIRECTION_REVERSE) ?
        EMM_STEPPER_DIRECTION_BIT : 0U;

    return direction_bit | (speed_level & EMM_STEPPER_SPEED_MASK);
}

static bool EmmStepperProtocol_IsReadCommandValid(
    EmmStepper_ReadCommand_e command)
{
    return (command == EMM_STEPPER_READ_ENCODER) ||
           (command == EMM_STEPPER_READ_INPUT_PULSES) ||
           (command == EMM_STEPPER_READ_REAL_POSITION) ||
           (command == EMM_STEPPER_READ_POSITION_ERROR) ||
           (command == EMM_STEPPER_READ_ENABLE_STATE) ||
           (command == EMM_STEPPER_READ_STALL_FLAG);
}

bool EmmStepperProtocol_BuildEnable(uint8_t address,
                                    bool enabled,
                                    EmmStepper_Frame_s *frame)
{
    if ((frame == NULL) || !EmmStepperProtocol_IsAddressValid(address)) {
        return false;
    }

    frame->data[0] = address;
    frame->data[1] = EMM_STEPPER_COMMAND_ENABLE;
    frame->data[2] = enabled ? 0x01U : 0x00U;
    frame->length = 3U;
    return true;
}

bool EmmStepperProtocol_BuildRun(uint8_t address,
                                 EmmStepper_Direction_e direction,
                                 uint8_t speed_level,
                                 EmmStepper_Frame_s *frame)
{
    if ((frame == NULL) || !EmmStepperProtocol_IsAddressValid(address) ||
        !EmmStepperProtocol_IsDirectionValid(direction) ||
        (speed_level > EMM_STEPPER_SPEED_MASK)) {
        return false;
    }

    frame->data[0] = address;
    frame->data[1] = EMM_STEPPER_COMMAND_RUN;
    frame->data[2] = EmmStepperProtocol_EncodeDirectionSpeed(
        direction,
        speed_level);
    frame->length = 3U;
    return true;
}

bool EmmStepperProtocol_BuildStop(uint8_t address,
                                  EmmStepper_Frame_s *frame)
{
    if ((frame == NULL) || !EmmStepperProtocol_IsAddressValid(address)) {
        return false;
    }

    frame->data[0] = address;
    frame->data[1] = EMM_STEPPER_COMMAND_STOP;
    frame->length = 2U;
    return true;
}

bool EmmStepperProtocol_BuildMove(uint8_t address,
                                  EmmStepper_Direction_e direction,
                                  uint8_t speed_level,
                                  uint16_t pulse_count,
                                  EmmStepper_Frame_s *frame)
{
    if ((frame == NULL) || !EmmStepperProtocol_IsAddressValid(address) ||
        !EmmStepperProtocol_IsDirectionValid(direction) ||
        (speed_level > EMM_STEPPER_SPEED_MASK)) {
        return false;
    }

    frame->data[0] = address;
    frame->data[1] = EMM_STEPPER_COMMAND_MOVE;
    frame->data[2] = EmmStepperProtocol_EncodeDirectionSpeed(
        direction,
        speed_level);

    /* 手册规定脉冲数使用大端顺序，高8位必须先发送。 */
    frame->data[3] = (uint8_t)(pulse_count >> 8U);
    frame->data[4] = (uint8_t)pulse_count;
    frame->length = 5U;
    return true;
}

bool EmmStepperProtocol_BuildRead(uint8_t address,
                                  EmmStepper_ReadCommand_e command,
                                  EmmStepper_Frame_s *frame)
{
    if ((frame == NULL) || !EmmStepperProtocol_IsAddressValid(address) ||
        !EmmStepperProtocol_IsReadCommandValid(command)) {
        return false;
    }

    frame->data[0] = address;
    frame->data[1] = (uint8_t)command;
    frame->length = 2U;
    return true;
}

bool EmmStepperProtocol_ParseU8(uint8_t address,
                                const uint8_t *response,
                                uint8_t length,
                                uint8_t *value)
{
    if ((response == NULL) || (value == NULL) || (length != 2U) ||
        !EmmStepperProtocol_IsAddressValid(address) ||
        (response[0] != address)) {
        return false;
    }

    *value = response[1];
    return true;
}

bool EmmStepperProtocol_ParseU16(uint8_t address,
                                 const uint8_t *response,
                                 uint8_t length,
                                 uint16_t *value)
{
    if ((response == NULL) || (value == NULL) || (length != 3U) ||
        !EmmStepperProtocol_IsAddressValid(address) ||
        (response[0] != address)) {
        return false;
    }

    /* 所有多字节应答均为高8位在前，因此按大端顺序恢复数值。 */
    *value = ((uint16_t)response[1] << 8U) |
             (uint16_t)response[2];
    return true;
}

bool EmmStepperProtocol_ParseI16(uint8_t address,
                                 const uint8_t *response,
                                 uint8_t length,
                                 int16_t *value)
{
    uint16_t raw_value;

    if ((value == NULL) ||
        !EmmStepperProtocol_ParseU16(address,
                                     response,
                                     length,
                                     &raw_value)) {
        return false;
    }

    *value = (int16_t)raw_value;
    return true;
}

bool EmmStepperProtocol_ParseI32(uint8_t address,
                                 const uint8_t *response,
                                 uint8_t length,
                                 int32_t *value)
{
    uint32_t raw_value;

    if ((response == NULL) || (value == NULL) || (length != 5U) ||
        !EmmStepperProtocol_IsAddressValid(address) ||
        (response[0] != address)) {
        return false;
    }

    raw_value = ((uint32_t)response[1] << 24U) |
                ((uint32_t)response[2] << 16U) |
                ((uint32_t)response[3] << 8U) |
                (uint32_t)response[4];
    *value = (int32_t)raw_value;
    return true;
}
