/**
  ******************************************************************************
  * @file           : bmp_opera.h
  * @author         : Kevin_WWW
  * @brief          : None
  * @attention      : None
  * @date           : 2026/2/10
  ******************************************************************************
  */
#ifndef DEMO18_2BMPFILE_BMP_OPERA_H
#define DEMO18_2BMPFILE_BMP_OPERA_H

#include "main.h"
#include "ff.h"
#include "lcd.h"


#define LCD_WIDTH  240  // 屏幕宽度
#define LCD_HEIGHT 320  // 屏幕高度

#pragma pack(push, 1)
typedef struct {
    uint16_t bfType;      // "BM"
    uint32_t bfSize;
    uint16_t bfReserved1;
    uint16_t bfReserved2;
    uint32_t bfOffBits;
} BMPHeader;

typedef struct {
    uint32_t biSize;
    int32_t  biWidth;
    int32_t  biHeight;
    uint16_t biPlanes;
    uint16_t biBitCount;
    uint32_t biCompression;
    uint32_t biSizeImage;
    int32_t  biXPelsPerMeter;
    int32_t  biYPelsPerMeter;
    uint32_t biClrUsed;
    uint32_t biClrImportant;
} BMPInfoHeader;
#pragma pack(pop)

FRESULT draw_bmp_file(uint16_t x, uint16_t y, uint8_t * filename);
FRESULT print_screen( uint8_t * filename);

#endif //DEMO18_2BMPFILE_BMP_OPERA_H
