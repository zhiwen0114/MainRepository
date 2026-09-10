//
// Created by YZW on 2026/4/19.
//

#include "proto.h"
#include "string.h"
#include "stdint.h"

// CRC8: poly 0x31, init 0xFF
uint8_t proto_crc8(const uint8_t *p, uint16_t len)
{
    uint8_t crc = 0xFF;
    for (uint16_t i = 0; i < len; i++)
    {
        crc ^= p[i];
        for (uint8_t j = 0; j < 8; j++)
        {
            //HEX 0x80 = BIN 1000 0000
            if (crc & 0x80) crc = (crc << 1) ^ 0x31;
            else            crc = (crc << 1);
        }//这里的计算方式采用视频中讲的第二种理解方式
    }
    return crc;
}

// CRC16-IBM: poly 0x1021, init 0xFFFF
static uint16_t crc16_calc(const uint8_t *p, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++)
    {
        crc ^= ((uint16_t)p[i] << 8);
        for (uint8_t j = 0; j < 8; j++)
        {
            if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
            else              crc = (crc << 1);
        }
    }
    return crc;
}

uint16_t proto_pack(uint8_t seq, const uint8_t *data, uint16_t data_len, uint8_t *out_buf)
{
    if (data_len > PROTO_MAX_DATA_LEN) return 0;

    // header
    out_buf[0] = PROTO_SOF;
    out_buf[1] = (uint8_t)(data_len & 0xFF);         // len low
    out_buf[2] = (uint8_t)((data_len >> 8) & 0xFF);  // len high
    out_buf[3] = seq;
    out_buf[4] = proto_crc8(out_buf, 4);             // 对前4字节做CRC8

    // data
    if (data_len > 0 && data != 0)
    {
        memcpy(&out_buf[5], data, data_len);
    }

    // crc16 对 header+data 做
    uint16_t crc16 = crc16_calc(out_buf, (uint16_t)(PROTO_HEADER_LEN + data_len));
    out_buf[5 + data_len] = (uint8_t)(crc16 & 0xFF);         // low
    out_buf[6 + data_len] = (uint8_t)((crc16 >> 8) & 0xFF);  // high

    return (uint16_t)(PROTO_HEADER_LEN + data_len + PROTO_TAIL_LEN);
}

uint8_t proto_unpack(const uint8_t *in_buf, uint16_t in_len, uint8_t *out_seq, uint8_t *out_data, uint16_t *out_data_len)
{
    if (in_len < (PROTO_HEADER_LEN + PROTO_TAIL_LEN)) return 0;
    if (in_buf[0] != PROTO_SOF) return 0;

    uint16_t data_len = (uint16_t)in_buf[1] | ((uint16_t)in_buf[2] << 8);
    uint16_t total_len = (uint16_t)(PROTO_HEADER_LEN + data_len + PROTO_TAIL_LEN);

    if (data_len > PROTO_MAX_DATA_LEN) return 0;
    if (in_len != total_len) return 0;

    // header crc8
    uint8_t crc8 = proto_crc8(in_buf, 4);
    if (crc8 != in_buf[4]) return 0;

    // frame crc16
    uint16_t crc16_calc_val = crc16_calc(in_buf, (uint16_t)(PROTO_HEADER_LEN + data_len));
    uint16_t crc16_recv = (uint16_t)in_buf[5 + data_len] | ((uint16_t)in_buf[6 + data_len] << 8);
    if (crc16_calc_val != crc16_recv) return 0;

    if (out_seq) *out_seq = in_buf[3];
    if (out_data_len) *out_data_len = data_len;
    if (out_data && data_len > 0) memcpy(out_data, &in_buf[5], data_len);

    return 1;
}