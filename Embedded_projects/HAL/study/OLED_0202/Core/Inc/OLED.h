//
// Created by YZW on 2026/2/2.
//

#ifndef OLED_0202_OLED_H
#define OLED_0202_OLED_H

#include "i2c.h"

void OLED_Init();
void OLED_Test();
void OLED_NewFrame();
void OLED_ShowFrame();
void OLED_SetPixel(uint8_t x,uint8_t y);
#endif //OLED_0202_OLED_H