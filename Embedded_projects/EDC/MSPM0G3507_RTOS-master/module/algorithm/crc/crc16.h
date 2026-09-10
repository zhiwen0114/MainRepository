/**
 ******************************************************************************
 * @file    crc16.h
 * @author  Xun Wei
 * @brief   Modbus CRC16 公共算法接口声明
 * @note    本文件属于 module/algorithm 层，提供与硬件无关的 CRC16/Modbus 校验能力。
 *          返回值采用数值形式；写入 Modbus 帧时应先发送低字节，再发送高字节。
 ******************************************************************************
 */

#ifndef CRC16_H
#define CRC16_H

#include <stdint.h>

#define CRC16_MODBUS_INITIAL_VALUE 0xFFFFU /**< CRC16/Modbus 初始值 */
#define CRC16_MODBUS_POLYNOMIAL 0xA001U    /**< CRC16/Modbus 反射多项式 */

/**
 * @brief  计算一段数据的 CRC16/Modbus 校验值
 * @param  data 待校验数据指针；length 非零时不允许为空，length 为零时可为空
 * @param  length 待校验数据长度，单位 byte，范围 0..65535
 * @return CRC16/Modbus 数值结果；空指针且 length 非零时返回初始值 0xFFFF
 * @note   使用初始值 0xFFFF、反射多项式 0xA001、无最终异或。
 *         结果写入 Modbus 帧时必须按低字节、再高字节的顺序发送。
 */
uint16_t CRC16_Modbus_Calculate(const uint8_t* data, uint16_t length);

#endif /* CRC16_H */
