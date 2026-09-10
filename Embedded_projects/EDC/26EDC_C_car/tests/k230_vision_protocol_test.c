#include "k230_vision_protocol.h"

#include <assert.h>
#include <stdio.h>

static bool FeedBytes(K230VisionParser_s *parser,
                      const uint8_t *bytes,
                      uint8_t length,
                      K230VisionFrame_s *frame)
{
    uint8_t index;
    bool completed = false;

    for (index = 0U; index < length; index++) {
        completed = K230VisionProtocol_PushByte(parser, bytes[index], frame);
    }
    return completed;
}

int main(void)
{
    K230VisionParser_s parser;
    K230VisionFrame_s source = {-321, 1U, 254U};
    K230VisionFrame_s result = {0};
    uint8_t bytes[K230_VISION_FRAME_LENGTH];

    K230VisionProtocol_Init(&parser);
    K230VisionProtocol_BuildFrame(&source, bytes);

    /* 帧头前的噪声不影响随后完整帧的有符号像素解析。 */
    assert(!K230VisionProtocol_PushByte(&parser, 0x11U, &result));
    assert(!K230VisionProtocol_PushByte(&parser, 0xA5U, &result));
    assert(!K230VisionProtocol_PushByte(&parser, 0xA5U, &result));
    assert(FeedBytes(&parser,
                     &bytes[1],
                     K230_VISION_FRAME_LENGTH - 1U,
                     &result));
    assert(result.ball_pixel == -321);
    assert(result.valid == 1U);
    assert(result.frame_id == 254U);

    /* 校验错误和非法有效位都必须被拒绝，之后仍能解析下一帧。 */
    bytes[6] ^= 0x01U;
    assert(!FeedBytes(&parser, bytes, K230_VISION_FRAME_LENGTH, &result));
    K230VisionProtocol_BuildFrame(&source, bytes);
    bytes[4] = 2U;
    bytes[6]++;
    assert(!FeedBytes(&parser, bytes, K230_VISION_FRAME_LENGTH, &result));
    K230VisionProtocol_BuildFrame(&source, bytes);
    assert(FeedBytes(&parser, bytes, K230_VISION_FRAME_LENGTH, &result));

    puts("k230_vision_protocol_test: PASS");
    return 0;
}
