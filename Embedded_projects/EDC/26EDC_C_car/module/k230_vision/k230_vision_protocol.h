#ifndef K230_VISION_PROTOCOL_H
#define K230_VISION_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

/** @brief K230位置帧固定长度：双字节帧头、4字节数据和1字节校验。 */
#define K230_VISION_FRAME_LENGTH (7U)

/** @brief 一帧已经通过帧头、有效位和累加校验的数据。 */
typedef struct {
    int16_t ball_pixel; /**< 小球沿摆杆轴线的一维有符号像素坐标。 */
    uint8_t valid;      /**< 1表示识别有效，0表示本帧没有可靠识别。 */
    uint8_t frame_id;   /**< K230每取得一张新图像后递增，允许自然回绕。 */
} K230VisionFrame_s;

/** @brief 逐字节解析器，允许从噪声和半帧数据中自动重新寻找帧头。 */
typedef struct {
    uint8_t data[K230_VISION_FRAME_LENGTH];
    uint8_t index;
} K230VisionParser_s;

/** @brief 清空解析器，下一字节重新等待0xA5帧头。 */
void K230VisionProtocol_Init(K230VisionParser_s *parser);

/**
 * @brief 输入一个UART字节并尝试产生完整位置帧
 * @retval true 已得到一帧正确数据，frame已更新
 * @retval false 尚未收满或本帧校验失败
 */
bool K230VisionProtocol_PushByte(K230VisionParser_s *parser,
                                 uint8_t byte,
                                 K230VisionFrame_s *frame);

/** @brief 供K230端或宿主机测试组装同格式帧。 */
void K230VisionProtocol_BuildFrame(const K230VisionFrame_s *frame,
                                   uint8_t output[K230_VISION_FRAME_LENGTH]);

#endif
