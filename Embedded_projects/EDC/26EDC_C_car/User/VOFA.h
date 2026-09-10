#include "stdint.h"


#ifndef __VOFA_H
#define __VOFA_H

/** @brief VOFA串口发送等待超时次数，便于确认是否卡在UART外设 */
extern volatile uint32_t gVofaTransmitTimeoutCount;

void VOFA_print(float *Data, uint8_t Channl_Count);

#endif
