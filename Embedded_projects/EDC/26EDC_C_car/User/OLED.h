#include "stdint.h"

#ifndef __OLED_H
#define __OLED_H

/** @brief OLED通信失败总次数，便于调试器判断是否出现过总线干扰 */
extern volatile uint32_t gOLEDCommunicationErrorCount;

void OLED_Clear(void);
void OLED_Init(void);
void OLED_Service(void);
void OLED_ShowChar(uint8_t Line, uint8_t Column, char Char);
void OLED_ShowString(uint8_t Line, uint8_t Column, char *String);
void OLED_ShowNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);
void OLED_ShowSignedNum(uint8_t Line, uint8_t Column, int32_t Number, uint8_t Length);
void OLED_ShowHexNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);
void OLED_ShowBinNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);
void OLED_ShowSignedFloat(uint8_t Line, uint8_t Column, float Number, uint8_t ZhengLength,uint8_t XiaoLength);
void OLED_ShowFloat(uint8_t Line, uint8_t Column, float Number, uint8_t ZhengLength,uint8_t XiaoLength);

#endif
