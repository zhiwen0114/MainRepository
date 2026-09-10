#include "bsp_k230_vision.h"

#include "ti_msp_dl_config.h"

#include <stddef.h>

/** @brief 32MHz总线时钟、16倍过采样下115200波特率的整数和小数分频。 */
#define BSP_K230_UART_IBRD_115200 (17U)
#define BSP_K230_UART_FBRD_115200 (23U)

/** @brief 64字节可容纳9帧以上数据，掩码要求容量保持2的整数次幂。 */
#define BSP_K230_RX_BUFFER_SIZE (64U)
#define BSP_K230_RX_BUFFER_MASK (BSP_K230_RX_BUFFER_SIZE - 1U)

static volatile uint8_t bspK230RxBuffer[BSP_K230_RX_BUFFER_SIZE];
static volatile uint8_t bspK230RxWriteIndex;
static volatile uint8_t bspK230RxReadIndex;
static volatile uint32_t bspK230RxOverflowCount;

void BspK230Vision_Init(void)
{
    uint8_t discarded_byte;

    bspK230RxWriteIndex = 0U;
    bspK230RxReadIndex = 0U;
    bspK230RxOverflowCount = 0U;

    /* UART3由SysConfig完成引脚和时钟初始化，此处只覆盖原来的9600分频。 */
    DL_UART_Main_disable(UART_0_INST);
    DL_UART_Main_setOversampling(UART_0_INST, DL_UART_OVERSAMPLING_RATE_16X);
    DL_UART_Main_setBaudRateDivisor(UART_0_INST,
                                    BSP_K230_UART_IBRD_115200,
                                    BSP_K230_UART_FBRD_115200);
    DL_UART_Main_setRXFIFOThreshold(UART_0_INST,
                                    DL_UART_RX_FIFO_LEVEL_ONE_ENTRY);
    while (DL_UART_Main_receiveDataCheck(UART_0_INST, &discarded_byte)) {
    }
    DL_UART_Main_enableInterrupt(UART_0_INST, DL_UART_MAIN_INTERRUPT_RX);
    DL_UART_Main_enable(UART_0_INST);
    NVIC_ClearPendingIRQ(UART_0_INST_INT_IRQN);
    NVIC_EnableIRQ(UART_0_INST_INT_IRQN);
}

bool BspK230Vision_ReadByte(uint8_t *byte)
{
    uint8_t read_index;

    if (byte == NULL) {
        return false;
    }

    read_index = bspK230RxReadIndex;
    if (read_index == bspK230RxWriteIndex) {
        return false;
    }

    *byte = bspK230RxBuffer[read_index];
    bspK230RxReadIndex = (uint8_t)((read_index + 1U) & BSP_K230_RX_BUFFER_MASK);
    return true;
}

uint32_t BspK230Vision_GetOverflowCount(void)
{
    return bspK230RxOverflowCount;
}

void UART_0_INST_IRQHandler(void)
{
    uint8_t byte;
    uint8_t next_write_index;

    if (DL_UART_Main_getPendingInterrupt(UART_0_INST) !=
        DL_UART_MAIN_IIDX_RX) {
        return;
    }

    /* 中断中只搬运FIFO；校验、换算和控制均由10ms主循环完成。 */
    while (DL_UART_Main_receiveDataCheck(UART_0_INST, &byte)) {
        next_write_index = (uint8_t)((bspK230RxWriteIndex + 1U) &
                                     BSP_K230_RX_BUFFER_MASK);
        if (next_write_index == bspK230RxReadIndex) {
            bspK230RxOverflowCount++;
        } else {
            bspK230RxBuffer[bspK230RxWriteIndex] = byte;
            bspK230RxWriteIndex = next_write_index;
        }
    }
}
