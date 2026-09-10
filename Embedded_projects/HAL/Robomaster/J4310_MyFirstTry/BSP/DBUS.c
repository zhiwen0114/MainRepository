//
// Created by YZW on 2026/7/28.
//

#include "DBUS.h"
#include <string.h>

#define DR16_DMA_BUFFER_SIZE 32U

static uint8_t s_rx_buffer[DR16_DMA_BUFFER_SIZE]
    __attribute__((section(".dma_buffer"), aligned(32)));

static UART_HandleTypeDef *s_uart = NULL;
static DR16_Data_t s_data;

static bool DR16_DecodeFrame(const uint8_t *frame,
                             DR16_Data_t *output);

static HAL_StatusTypeDef DR16_StartReceive(void)
{
    HAL_StatusTypeDef status;

    status = HAL_UARTEx_ReceiveToIdle_DMA(
        s_uart,
        s_rx_buffer,
        sizeof(s_rx_buffer));

    if (status == HAL_OK)
    {
        __HAL_DMA_DISABLE_IT(s_uart->hdmarx, DMA_IT_HT);
    }

    return status;
}

HAL_StatusTypeDef DR16_Init(UART_HandleTypeDef *huart)
{
    if ((huart == NULL) || (huart->hdmarx == NULL))
    {
        return HAL_ERROR;
    }

    s_uart = huart;
    memset(s_rx_buffer, 0, sizeof(s_rx_buffer));
    memset(&s_data, 0, sizeof(s_data));

    return DR16_StartReceive();
}

static bool DR16_DecodeFrame(const uint8_t *frame, DR16_Data_t *output)
{
    //缓冲接收字节
    uint16_t channel[DR16_CHANNEL_COUNT];
    DR16_SwitchPosition_t switch_left;
    DR16_SwitchPosition_t switch_right;

    if ((frame == NULL)||(output==NULL))
    {
        return false;
    }

    //这里是因为大疆协议规定小端传输，第一个通道的11bit数据实际上在frame[0]和frame[1]的低三位
    channel[0] = (uint16_t)((frame[0] |
                            ((uint16_t)frame[1] << 8)) & 0x07FFU);

    channel[1] = (uint16_t)((((uint16_t)frame[1] >> 3) |
                             ((uint16_t)frame[2] << 5)) & 0x07FFU);

    channel[2] = (uint16_t)((((uint16_t)frame[2] >> 6) |
                             ((uint16_t)frame[3] << 2) |
                             ((uint16_t)frame[4] << 10)) & 0x07FFU);

    channel[3] = (uint16_t)((((uint16_t)frame[4] >> 1) |
                             ((uint16_t)frame[5] << 7)) & 0x07FFU);

    switch_left = (DR16_SwitchPosition_t)((frame[5] >> 4) & 0x03U);
    switch_right = (DR16_SwitchPosition_t)((frame[5] >> 6) & 0x03U);

    //保留字段
    channel[4] = (uint16_t)((frame[16] |
                             ((uint16_t)frame[17] << 8)) & 0x07FFU);


    //数据的合法性检查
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

    for (uint32_t i =0U; i < DR16_CHANNEL_COUNT; i++)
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

    memcpy(output, &s_data, sizeof(*output));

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

void DR16_HandleRxEvent(UART_HandleTypeDef *huart,
                        uint16_t received_length)
{
    HAL_StatusTypeDef status;

    if ((huart == NULL) || (huart != s_uart))
    {
        return;
    }

    s_data.last_received_length = received_length;

    if (received_length == RC_FRAME_LENGTH)
    {
        if (DR16_DecodeFrame(s_rx_buffer, &s_data))
        {
            s_data.last_update_ms = HAL_GetTick();
            s_data.valid_frame_count++;
        }
        else
        {
            s_data.invalid_frame_count++;
        }
    }
    else
    {
        /*
         * 上电时可能从一帧中间开始接收。
         * 本次数据丢弃，重新启动后会在下一帧恢复对齐。
         */
        s_data.invalid_frame_count++;
    }

    status = DR16_StartReceive();

    if (status != HAL_OK)
    {
        s_data.restart_error_count++;
    }
}

void DR16_HandleError(UART_HandleTypeDef *huart)
{
    HAL_StatusTypeDef status;

    if ((huart == NULL) || (huart != s_uart))
    {
        return;
    }

    s_data.uart_error_count++;

    /*
     * 清理UART和DMA的接收状态，再重新等待下一帧。
     */
    (void)HAL_UART_AbortReceive(huart);

    status = DR16_StartReceive();

    if (status != HAL_OK)
    {
        s_data.restart_error_count++;
    }
}
