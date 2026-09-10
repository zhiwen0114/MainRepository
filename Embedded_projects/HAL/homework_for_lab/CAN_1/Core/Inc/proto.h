//
// Created by YZW on 2026/4/19.
//

#ifndef __PROTO_H__
#define __PROTO_H__

#include "stdint.h"

#define PROTO_SOF            0xA5
#define PROTO_HEADER_LEN     5      // SOF(1)+len(2)+seq(1)+crc8(1)
#define PROTO_TAIL_LEN       2      // crc16(2)
#define PROTO_MAX_DATA_LEN   128    // 先给个练习值，可改大

// 打包后总长度 = 5 + data_len + 2
uint16_t proto_pack(uint8_t seq, const uint8_t *data, uint16_t data_len, uint8_t *out_buf);

// 校验并解包：成功返回1，失败返回0
uint8_t proto_unpack(const uint8_t *in_buf, uint16_t in_len, uint8_t *out_seq, uint8_t *out_data, uint16_t *out_data_len);

// CRC8: poly 0x31, init 0xFF
uint8_t proto_crc8(const uint8_t *p, uint16_t len);

#endif