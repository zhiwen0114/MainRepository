#include "uart_debug.h"

/* 调试串口句柄 */
static UART_HandleTypeDef *debug_huart = NULL;

/* ==================== 初始化 ==================== */
void UART_Debug_Init(void)
{
    debug_huart = &huart2;
    
    UART_Debug_SendString("\r\n");
    UART_Debug_SendString("========================================\r\n");
    UART_Debug_SendString("       UART Debug System Started\r\n");
    UART_Debug_SendString("       Baudrate: 115200, 8N1\r\n");
    UART_Debug_SendString("========================================\r\n");
    UART_Debug_SendString("\r\n");
}

/* ==================== 发送字符串 ==================== */
void UART_Debug_SendString(char *str)
{
    if (debug_huart == NULL || str == NULL) return;
    
    uint16_t len = strlen(str);
    if (len > 0) {
        HAL_UART_Transmit(debug_huart, (uint8_t*)str, len, 100);
    }
}

/* ==================== 发送HEX数据 ==================== */
void UART_Debug_SendHex(uint8_t *data, uint16_t len)
{
    char hex_str[8];
    uint16_t i;
    
    if (debug_huart == NULL || data == NULL || len == 0) return;
    
    for (i = 0; i < len; i++) {
        sprintf(hex_str, "%02X ", data[i]);
        HAL_UART_Transmit(debug_huart, (uint8_t*)hex_str, 3, 100);
        
        if ((i + 1) % 16 == 0 && i < len - 1) {
            UART_Debug_SendString("\r\n");
        }
    }
    UART_Debug_SendString("\r\n");
}

/* ==================== 格式化打印 ==================== */
void UART_Debug_Printf(const char *format, ...)
{
    char buffer[256];
    va_list args;
    uint16_t len;
    
    if (debug_huart == NULL || format == NULL) return;
    
    va_start(args, format);
    len = vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    
    if (len > 0 && len < sizeof(buffer)) {
        HAL_UART_Transmit(debug_huart, (uint8_t*)buffer, len, 100);
    }
}

/* ==================== 发送换行 ==================== */
void UART_Debug_NewLine(void)
{
    UART_Debug_SendString("\r\n");
}

/* ==================== 发送分隔线 ==================== */
void UART_Debug_Separator(char *title)
{
    char buffer[64];
    
    UART_Debug_SendString("\r\n");
    sprintf(buffer, "========== %s ==========\r\n", title ? title : "");
    UART_Debug_SendString(buffer);
}