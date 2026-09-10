/**
 ******************************************************************************
 * @file    crc16.c
 * @author  Xun Wei
 * @brief   Modbus CRC16 公共算法实现
 * @note    本文件属于 module/algorithm 层，不依赖 BSP、芯片 SDK 或动态内存。
 ******************************************************************************
 */

#include "crc16.h"

#include <stddef.h>

/**
 * @brief  计算一段数据的 CRC16/Modbus 校验值
 * @param  data 待校验数据指针；length 非零时不允许为空，length 为零时可为空
 * @param  length 待校验数据长度，单位 byte，范围 0..65535
 * @return CRC16/Modbus 数值结果；空指针且 length 非零时返回初始值 0xFFFF
 * @note   使用初始值 0xFFFF、反射多项式 0xA001、无最终异或。
 *         本实现按位计算，避免查表初始化状态和额外静态 RAM 占用。
 */
uint16_t CRC16_Modbus_Calculate(const uint8_t* data, uint16_t length)
{
    uint16_t crc = CRC16_MODBUS_INITIAL_VALUE;
    uint16_t index = 0U;
    uint8_t bit = 0U;

    if ((data == NULL) && (length != 0U))
    {
        return crc;
    }

    for (index = 0U; index < length; index++)
    {
        crc ^= data[index];

        for (bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 0x0001U) != 0U)
            {
                crc = (uint16_t)((crc >> 1U) ^ CRC16_MODBUS_POLYNOMIAL);
            } else
            {
                crc = (uint16_t)(crc >> 1U);
            }
        }
    }

    return crc;
}
