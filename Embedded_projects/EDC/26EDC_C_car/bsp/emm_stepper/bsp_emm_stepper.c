#include "bsp_emm_stepper.h"

#include "ti_msp_dl_config.h"

#include <stddef.h>

/** @brief 单字节等待UART1发送FIFO可写的最大轮询次数。 */
#define BSP_EMM_STEPPER_TX_TIMEOUT_LOOPS  (10000U)

static bool BspEmmStepper_SendFrame(const EmmStepper_Frame_s *frame)
{
    uint8_t index;

    if ((frame == NULL) || (frame->length == 0U) ||
        (frame->length > EMM_STEPPER_MAX_FRAME_LENGTH)) {
        return false;
    }

    /*
     * SysConfig中的UART_1_INST实际映射到MSPM0硬件UART1，
     * 使用PA17发送、PA18接收，当前配置为115200波特率、8N1。
     */
    for (index = 0U; index < frame->length; index++) {
        uint32_t timeout = BSP_EMM_STEPPER_TX_TIMEOUT_LOOPS;

        while (!DL_UART_Main_transmitDataCheck(
            UART_1_INST,
            frame->data[index])) {
            if (--timeout == 0U) {
                return false;
            }
        }
    }

    return true;
}

bool BspEmmStepper_SetEnabled(uint8_t address, bool enabled)
{
    EmmStepper_Frame_s frame;

    return EmmStepperProtocol_BuildEnable(address, enabled, &frame) &&
           BspEmmStepper_SendFrame(&frame);
}

bool BspEmmStepper_Run(uint8_t address,
                       EmmStepper_Direction_e direction,
                       uint8_t speed_level)
{
    EmmStepper_Frame_s frame;

    return EmmStepperProtocol_BuildRun(
               address,
               direction,
               speed_level,
               &frame) &&
           BspEmmStepper_SendFrame(&frame);
}

bool BspEmmStepper_Stop(uint8_t address)
{
    EmmStepper_Frame_s frame;

    return EmmStepperProtocol_BuildStop(address, &frame) &&
           BspEmmStepper_SendFrame(&frame);
}

bool BspEmmStepper_Move(uint8_t address,
                        EmmStepper_Direction_e direction,
                        uint8_t speed_level,
                        uint16_t pulse_count)
{
    EmmStepper_Frame_s frame;

    return EmmStepperProtocol_BuildMove(
               address,
               direction,
               speed_level,
               pulse_count,
               &frame) &&
           BspEmmStepper_SendFrame(&frame);
}

bool BspEmmStepper_Request(uint8_t address,
                           EmmStepper_ReadCommand_e command)
{
    EmmStepper_Frame_s frame;

    return EmmStepperProtocol_BuildRead(address, command, &frame) &&
           BspEmmStepper_SendFrame(&frame);
}

bool BspEmmStepper_Receive(uint8_t *data,
                           uint8_t length,
                           uint32_t timeout_loops_per_byte)
{
    uint8_t index;

    if ((data == NULL) || (length == 0U) ||
        (timeout_loops_per_byte == 0U)) {
        return false;
    }

    for (index = 0U; index < length; index++) {
        uint32_t timeout = timeout_loops_per_byte;

        /* 每个字节独立计时，使低波特率下的连续应答仍有完整接收时间。 */
        while (!DL_UART_Main_receiveDataCheck(UART_1_INST, &data[index])) {
            if (--timeout == 0U) {
                return false;
            }
        }
    }

    return true;
}

void BspEmmStepper_ClearReceive(void)
{
    uint8_t discarded_data;

    /* 读到FIFO为空为止，避免上一条命令的迟到应答污染下一次解析。 */
    while (DL_UART_Main_receiveDataCheck(UART_1_INST, &discarded_data)) {
    }
}
