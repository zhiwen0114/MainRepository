//
// Created by YZW on 2026/7/27.
//

#include "DBUS_2.h"
#include "remote_uart_dma.h"
#include  "string.h"


/******************************变量声明******************************/

static  DR16_Data_t s_dbus_data;

/******************************回调声明******************************/


static bool DR16_DecodeFrame(const uint8_t *frame, DR16_Data_t *output)
{
    uint16_t channel[DR16_CHANNEL_COUNT];
    DR16_SwitchPosition_t switch_left;
    DR16_SwitchPosition_t switch_right;

    if ((frame == NULL) || (output == NULL))
    {
        return false;
    }

    channel[0] = (uint16_t)((frame[0] |
                            ((uint16_t)frame[1] << 8)) & 0x07FFU);
    channel[1] = (uint16_t)((((uint16_t)frame[1] >> 3) |
                            ((uint16_t)frame[2] << 5)) & 0x07FFU);
    channel[2] = (uint16_t)((((uint16_t)frame[2] >> 6) |
                            ((uint16_t)frame[3] << 2) |
                            ((uint16_t)frame[4] << 10)) & 0x07FFU);
    channel[3] = (uint16_t)((((uint16_t)frame[4] >> 1) |
                            ((uint16_t)frame[5] << 7)) & 0x07FFU);
    channel[4] = (uint16_t)((frame[16] |
                            ((uint16_t)frame[17] << 8)) & 0x07FFU);

    switch_left = (DR16_SwitchPosition_t)((frame[5] >> 4) & 0x03U);
    switch_right = (DR16_SwitchPosition_t)((frame[5] >> 6) & 0x03U);

    for (uint32_t i = 0U; i < 4U; i++)
    {
        if ((channel[i] < DR16_CHANNEL_RAW_MIN) ||
            (channel[i] > DR16_CHANNEL_RAW_MAX))
        {
            return false;
        }
    }

    if ((switch_left < DR16_SWITCH_UP) ||
        (switch_left > DR16_SWITCH_MIDDLE) ||
        (switch_right < DR16_SWITCH_UP) ||
        (switch_right > DR16_SWITCH_MIDDLE))
    {
        return false;
    }

    for (uint32_t i = 0U; i < DR16_CHANNEL_COUNT; i++)
    {
        output->channel[i] = channel[i];
    }

    output->switch_left = switch_left;
    output->switch_right = switch_right;
    output->mouse.x = (int16_t)((uint16_t)frame[6] |
                                ((uint16_t)frame[7] << 8));
    output->mouse.y = (int16_t)((uint16_t)frame[8] |
                                ((uint16_t)frame[9] << 8));
    output->mouse.z = (int16_t)((uint16_t)frame[10] |
                                ((uint16_t)frame[11] << 8));
    output->mouse.left = frame[12];
    output->mouse.right = frame[13];
    output->Keyboard = frame[14];

    return true;
}

/**
 * @brief 处理公共 DMA 接收模块交付的一帧 DR16 数据。
 * 该函数运行在 DMA 中断上下文中。
 * 它负责：
 *   1. 检查帧长度；
 *   2. 调用 DR16 协议解析函数；
 *   3. 更新合法帧和非法帧计数；
 *   4. 更新最近一次合法帧的时间戳。
 * @param frame
 *     公共 DMA 缓冲区地址。
 * @param frame_length
 *     公共 DMA 实际配置的帧长度。
 * @param context
 *     指向 DR16_Data_t 数据快照的指针。
 * @return
 *     true  表示该帧解析成功。
 *     false 表示该帧被拒绝。
 */
static bool DR16_FrameHandler(const uint8_t *frame,uint16_t frame_length,void *context)
{
    DR16_Data_t *output;
    if ((frame == NULL) ||
        (context == NULL))
    {
        return false;
    }
    output = (DR16_Data_t *)context;
    /*
     * 公共 DMA 的长度必须与 DR16 协议帧长度一致。
     */
    if (frame_length != RC_FRAME_LENGTH)
    {
        output->invalid_frame_count++;
        return false;
    }
    /*
     * 保留原有 DR16 协议解析逻辑。
     */
    if (!DR16_DecodeFrame(frame, output))
    {
        output->invalid_frame_count++;
        return false;
    }
    output->last_update_ms = HAL_GetTick();
    output->valid_frame_count++;
    return true;
}



/**
 * @brief 启动 DR16 使用的公共 UART DMA 接收。
 */
HAL_StatusTypeDef DR16_Init(UART_HandleTypeDef *huart)
{
    /*
     * 先在清空数据前检查硬件参数和状态。
     * 这样重复初始化失败时，不会破坏已有数据快照。
     */
    if ((huart == NULL) ||
        (huart->hdmarx == NULL))
    {
        return HAL_ERROR;
    }

    if ((huart->RxState != HAL_UART_STATE_READY) ||
        (huart->hdmarx->State != HAL_DMA_STATE_READY))
    {
        return HAL_BUSY;
    }
    memset(&s_dbus_data, 0, sizeof(s_dbus_data));
    /*
     * 公共接收模块只负责 DMA。
     * DR16_FrameHandler() 负责 DR16 协议解析。
     */
    return RemoteUartDma_Start(
        huart,
        RC_FRAME_LENGTH,
        DR16_FrameHandler,
        &s_dbus_data
    );
}
/**
 * @brief 读取最近一次合法的DR16数据快照。
 * @param output 保存读取结果的结构体地址。
 * @return true表示已有合法数据且遥控器在线；
 *         false表示参数错误、尚未收到合法帧或遥控器已离线。
 */
bool DR16_Read(DR16_Data_t *output)
{
    uint32_t saved_primask;

    if (output == NULL)
    {
        return false;
    }

    /*
     * s_dbus_data由DMA中断更新，而主循环会读取整个结构体。
     * 复制期间短暂关闭中断，防止只读到一半时DMA回调修改数据。
     * 保存PRIMASK后再恢复，可以避免错误地开启调用前已经关闭的中断。
     */
    saved_primask = __get_PRIMASK();
    __disable_irq();

    memcpy(output, &s_dbus_data, sizeof(*output));

    __set_PRIMASK(saved_primask);

    /* valid_frame_count为0表示启动后还没有收到合法帧。 */
    if (output->valid_frame_count == 0U)
    {
        return false;
    }

    /*
     * 无符号减法能够正确处理HAL毫秒计数器回绕。
     * 超过50 ms没有合法数据，就认为遥控器离线。
     */
    if ((HAL_GetTick() - output->last_update_ms) >
        DR16_OFFLINE_TIMEOUT_MS)
    {
        return false;
    }
    return true;
}
