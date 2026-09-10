/**
  ******************************************************************************
  * @file           : bmp_opera.c
  * @author         : Kevin_WWW
  * @brief          : None
  * @attention      : None
  * @date           : 2026/2/10
  ******************************************************************************
  */
#include "bmp_opera.h"

#include <string.h>

uint16_t bgr24_to_rgb565(uint8_t r, uint8_t g, uint8_t b) {
    return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}

FRESULT draw_bmp_file(uint16_t x, uint16_t y, uint8_t * filename) {
    FIL file;
    FRESULT res = f_open(&file, (char *)filename, FA_READ);
    if (res != FR_OK) {
        f_close(&file);
        return res;
    }
    BMPHeader header;
    BMPInfoHeader info;
    UINT byte_count;
    res = f_read(&file, &header, sizeof(header), &byte_count);
    if (res != FR_OK || byte_count != sizeof(header)) {
        f_close(&file);
        return res;
    }
    res = f_read(&file, &info, sizeof(info), &byte_count);
    if (res != FR_OK || byte_count != sizeof(info)) {
        f_close(&file);
        return res;
    }

    if (info.biBitCount != 24 || info.biCompression != 0) {
        f_close(&file);
        return res;
    }

    int width = info.biWidth;
    int height = info.biHeight;
    int row_padded = (width * 3 + 3) & ~3;

    uint8_t *bmp_raw_data = (uint8_t *)malloc(row_padded * height);
    if (bmp_raw_data == NULL) {
        f_close(&file);
        free(bmp_raw_data);
        return res;
    }

    uint16_t *rgb565_data = (uint16_t *)malloc(width * height * sizeof(uint16_t));
    if (rgb565_data == NULL) {
        f_close(&file);
        free(rgb565_data);
        return res;
    }

    res = f_lseek(&file, header.bfOffBits);
    if (res != FR_OK) {
        f_close(&file);
        free(bmp_raw_data);
        free(rgb565_data);
        return res;
    }

    res = f_read(&file, bmp_raw_data, row_padded * height, &byte_count);
    if (res != FR_OK) {
        f_close(&file);
        free(bmp_raw_data);
        free(rgb565_data);
        return res;
    }

    int idx = 0;
    for (int y = 0; y < height; y++) {
        uint8_t *row = bmp_raw_data + (height - 1 - y) * row_padded;  // ⬅ BMP 从底往顶
        for (int x = 0; x < width; x++) {
            uint8_t b = row[x * 3 + 0];
            uint8_t g = row[x * 3 + 1];
            uint8_t r = row[x * 3 + 2];
            rgb565_data[idx++] = bgr24_to_rgb565(r, g, b);
        }
    }

    // TODO: 显示图片
    lcd_draw_picture(x, y, width, height, rgb565_data);

    f_close(&file);
    free(bmp_raw_data);
    free(rgb565_data);
    return res;
}

FRESULT print_screen( uint8_t * filename) {
    FIL file;
    FRESULT res = f_open(&file, (char *)filename,FA_CREATE_ALWAYS | FA_WRITE);
    if (res != FR_OK) {
        f_close(&file);
        return res;
    }

    UINT byte_written;
    int width = LCD_WIDTH;
    int height = LCD_HEIGHT;
    int row_padded = (width * 3 + 3) & ~3;

    BMPHeader header;
    BMPInfoHeader info;

    memset(&header, 0, sizeof(header));
    header.bfType = 0x4D42;      // "BM"
    header.bfSize = sizeof(header) + sizeof(info) + height * row_padded;
    header.bfOffBits = sizeof(header) + sizeof(info);

    memset(&info, 0, sizeof(info));
    info.biSize = 40;
    info.biWidth = width;
    info.biHeight = height;
    info.biPlanes = 1;
    info.biBitCount = 24;
    info.biCompression = 0;
    info.biSizeImage = height * row_padded;

    res = f_write(&file, &header, sizeof(header), &byte_written);
    if (res != FR_OK || byte_written != sizeof(header)) {
        f_close(&file);
        return res;
    }

    res = f_write(&file, &info, sizeof(info), &byte_written);
    if (res != FR_OK || byte_written != sizeof(info)) {
        f_close(&file);
        return res;
    }


    uint8_t *row_buf = (uint8_t *)malloc(row_padded);
    if (row_buf == NULL) {
        free(row_buf);
        return FR_DISK_ERR; // 内存分配失败
    }
    memset(row_buf, 0, row_padded); // 初始化填充0

    uint16_t rgb565_point_data;
    for (int y = height - 1; y >= 0; y--) {
        for (int x = 0; x < width; x++) {
            rgb565_point_data = lcd_read_point(x, y);
            uint8_t r_8bit = ((rgb565_point_data >> 11) & 0x1F) << 3; // R5→R8
            uint8_t g_8bit = ((rgb565_point_data >> 5) & 0x3F) << 2;  // G6→G8
            uint8_t b_8bit = (rgb565_point_data & 0x1F) << 3;         // B5→B8
            row_buf[x * 3 + 0] = b_8bit;  // B分量
            row_buf[x * 3 + 1] = g_8bit;  // G分量
            row_buf[x * 3 + 2] = r_8bit;  // R分量
        }
        res = f_write(&file, row_buf, row_padded, &byte_written);
        if (res != FR_OK || byte_written != row_padded) {
            break;
        }
    }
    free(row_buf);
    f_close(&file);
    return res;
}