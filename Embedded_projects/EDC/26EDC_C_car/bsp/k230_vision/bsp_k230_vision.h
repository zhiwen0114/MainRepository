#ifndef BSP_K230_VISION_H
#define BSP_K230_VISION_H

#include <stdbool.h>
#include <stdint.h>

/** @brief 将空闲UART3重新配置为115200并开启单字节接收中断。 */
void BspK230Vision_Init(void);

/** @brief 从中断环形缓冲区取出一个字节，缓冲区为空时返回false。 */
bool BspK230Vision_ReadByte(uint8_t *byte);

/** @brief 返回因主循环长期未取数而丢弃的字节总数。 */
uint32_t BspK230Vision_GetOverflowCount(void);

#endif
