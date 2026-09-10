#ifndef __UART_DEBUG_H
#define __UART_DEBUG_H

#include "main.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include "usart.h"
/* 初始化调试串口 */
void UART_Debug_Init(void);

/* 发送字符串 */
void UART_Debug_SendString(char *str);

/* 发送HEX数据（用于打印原始数据） */
void UART_Debug_SendHex(uint8_t *data, uint16_t len);

/* 格式化打印（类似printf，但使用指定串口） */
void UART_Debug_Printf(const char *format, ...);

/* 发送换行 */
void UART_Debug_NewLine(void);

/* 发送分隔线 */
void UART_Debug_Separator(char *title);

#endif /* __UART_DEBUG_H */