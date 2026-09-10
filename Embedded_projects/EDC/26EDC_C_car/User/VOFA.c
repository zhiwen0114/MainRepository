#include "VOFA.h"
#include "string.h"
#include "stdio.h"
#include "ti_msp_dl_config.h"

/** @brief 单字节等待TX FIFO可写的最大轮询次数 */
#define VOFA_UART_TIMEOUT_LOOPS (10000U)

/** @brief VOFA发送超时累计值，可通过调试器判断UART是否发生过阻塞 */
volatile uint32_t gVofaTransmitTimeoutCount = 0U;

static void UART_TX(uint8_t *Data, uint8_t len)
{
    uint8_t i = 0;
    for (i = 0; i < len; i++)
    {
        uint32_t timeout = VOFA_UART_TIMEOUT_LOOPS;

        /*
         * 不再使用无限期阻塞接口。正常情况下FIFO很快可写；若UART外设异常，
         * 放弃本帧剩余数据，让循迹、OLED和按键仍能继续运行。
         */
        while (!DL_UART_transmitDataCheck(VOFA_INST, Data[i])) {
            if (--timeout == 0U) {
                gVofaTransmitTimeoutCount++;
                return;
            }
        }
    }
}


void VOFA_print(float *Data, uint8_t Channl_Count)
{
    uint8_t i = 0;
    char temp[250];
    uint8_t offset = 0;
    for (i = 0; i < Channl_Count; i++)
    {
        if (i > 0)
        {
            offset += sprintf(temp + offset, ",");
        }
        offset += sprintf(temp + offset, "%.3f", Data[i]);
    }
    offset += sprintf(temp + offset, "\n");
    
    UART_TX((uint8_t *)temp, offset);
}

