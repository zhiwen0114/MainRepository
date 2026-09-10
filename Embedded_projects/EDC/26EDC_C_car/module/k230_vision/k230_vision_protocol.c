#include "k230_vision_protocol.h"

#include <stddef.h>

/** @brief 双字节帧头用于从任意UART字节位置重新同步。 */
#define K230_VISION_HEADER_0 (0xA5U)
#define K230_VISION_HEADER_1 (0x5AU)

/** @brief 对帧头和4字节数据求累加和，结果自然保留低8位。 */
static uint8_t K230VisionProtocol_Checksum(const uint8_t *data)
{
    uint8_t checksum = 0U;
    uint8_t index;

    for (index = 0U; index < (K230_VISION_FRAME_LENGTH - 1U); index++) {
        checksum = (uint8_t)(checksum + data[index]);
    }
    return checksum;
}

void K230VisionProtocol_Init(K230VisionParser_s *parser)
{
    if (parser != NULL) {
        parser->index = 0U;
    }
}

bool K230VisionProtocol_PushByte(K230VisionParser_s *parser,
                                 uint8_t byte,
                                 K230VisionFrame_s *frame)
{
    if ((parser == NULL) || (frame == NULL)) {
        return false;
    }

    /* 第一字节只接受0xA5，其他噪声直接丢弃。 */
    if (parser->index == 0U) {
        if (byte == K230_VISION_HEADER_0) {
            parser->data[0] = byte;
            parser->index = 1U;
        }
        return false;
    }

    /* 第二字节错误时保留连续出现的0xA5，减少重新同步等待。 */
    if (parser->index == 1U) {
        if (byte == K230_VISION_HEADER_1) {
            parser->data[1] = byte;
            parser->index = 2U;
        } else if (byte == K230_VISION_HEADER_0) {
            parser->data[0] = byte;
        } else {
            parser->index = 0U;
        }
        return false;
    }

    parser->data[parser->index++] = byte;
    if (parser->index < K230_VISION_FRAME_LENGTH) {
        return false;
    }

    parser->index = 0U;
    if ((parser->data[6] != K230VisionProtocol_Checksum(parser->data)) ||
        (parser->data[4] > 1U)) {
        return false;
    }

    frame->ball_pixel = (int16_t)((uint16_t)parser->data[2] |
                                  ((uint16_t)parser->data[3] << 8U));
    frame->valid = parser->data[4];
    frame->frame_id = parser->data[5];
    return true;
}

void K230VisionProtocol_BuildFrame(const K230VisionFrame_s *frame,
                                   uint8_t output[K230_VISION_FRAME_LENGTH])
{
    if ((frame == NULL) || (output == NULL)) {
        return;
    }

    output[0] = K230_VISION_HEADER_0;
    output[1] = K230_VISION_HEADER_1;
    output[2] = (uint8_t)((uint16_t)frame->ball_pixel & 0xFFU);
    output[3] = (uint8_t)(((uint16_t)frame->ball_pixel >> 8U) & 0xFFU);
    output[4] = (frame->valid != 0U) ? 1U : 0U;
    output[5] = frame->frame_id;
    output[6] = K230VisionProtocol_Checksum(output);
}
