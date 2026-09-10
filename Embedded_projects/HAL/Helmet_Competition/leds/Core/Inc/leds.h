#ifndef __LEDS_H__
#define __LEDS_H__

#include "main.h"
#include "Stdbool.h"
#include <string.h>
#include <math.h>


#define LED_COUNT 6  // 6个灯的灯带

#define RGB_COUNT 24 //每个LED所需的RGB 24位
#define HIGH 72// PWM占空比表示高电平，逻辑1： [ 高电平时间 = x / 90 × 1.25μs = 1μs ] => x = 72
#define LOW 18        // PWM占空比表示低电平，逻辑0： [ 高电平时间 = x / 90 × 1.25μs = 0.25μs ] => x = 18

#define WHITE  (RGB_Color_TypeDef){255, 255, 255}   //全白 #255
#define BLACK  (RGB_Color_TypeDef){0, 0, 0}   //全黑 #0

#define RED   (RGB_Color_TypeDef){255, 0, 0}  
#define GREEN (RGB_Color_TypeDef){0, 255, 0}   
#define BLUE  (RGB_Color_TypeDef){0, 0, 255}  
#define YELLOW (RGB_Color_TypeDef){255, 255, 0}  // 黄色

//单个LED的颜色控制结构体
typedef struct
{
	uint8_t R;
	uint8_t G;
	uint8_t B;
}RGB_Color_TypeDef; 
 

void Led_Single_Color(uint8_t Count, RGB_Color_TypeDef Color, float Brightness);  // 点亮前Count个灯
void Led_Multiple_Colors(uint8_t Count, RGB_Color_TypeDef Color[], float Brightness);  // 每个灯设置不同颜色
void Led_Last_N(uint8_t Count, RGB_Color_TypeDef Color, float Brightness);  // 点亮后Count个灯
void Led_Range(uint8_t Start, uint8_t End, RGB_Color_TypeDef Color, float Brightness);  // 点亮指定范围的灯
void Led_Alternate(uint8_t Mode, RGB_Color_TypeDef Color, float Brightness);  // 间隔点亮(奇偶位置)
uint8_t Led_Blink(uint32_t *State, uint16_t Interval, RGB_Color_TypeDef Color, float Brightness);  // 闪烁功能
void Led_Multiple_Blink(uint32_t States[], uint16_t Intervals[], RGB_Color_TypeDef Colors[], float Brightness);  // 每个灯独立闪烁
void Led_Double_Blink(uint32_t *State, RGB_Color_TypeDef Color, float Brightness);  // 双闪功能
void Led_Direction(uint32_t *State, uint8_t Side, RGB_Color_TypeDef Color, float Brightness);  // 转向效果，Side=0前3灯，Side=1后3灯
void RGB_Off(void);  // 关闭所有灯

#endif

