//
// Created by YZW on 2026/7/27.
//

#include "DBUS_2.h"
#include  "string.h"

/* 硬件双缓冲固定使用两个DMA目标地址：Memory 0和Memory 1。 */
#define DR16_DMA_BUFFER_COUNT  2U

/*
 * Cortex-M7的D-Cache Line大小为32字节。
 * 每个槽位占32字节，但DMA每次只接收RC_FRAME_LENGTH，即18字节。
 * 这样两个缓冲区不会共享同一条Cache Line。
 */
#define DR16_DMA_SLOT_SIZE     32U

/*
 * 确保DBUS帧能够完整放入一个DMA槽位。
 * 如果以后错误地增大RC_FRAME_LENGTH，编译阶段会直接报错。
 */
_Static_assert(RC_FRAME_LENGTH <= DR16_DMA_SLOT_SIZE,
               "DR16 frame is larger than DMA buffer slot");

/*
 * section(".dma_buffer")：
 *   把数组放入链接脚本定义的RAM_D2区域，供DMA1访问。
 *
 * aligned(32)：
 *   保证整个二维数组从32字节边界开始。
 *
 * s_前缀：
 *   表示该变量只在DBUS.c内部使用，不对其他模块公开。
 */
static uint8_t s_dbus_rx_buffer[DR16_DMA_BUFFER_COUNT][DR16_DMA_SLOT_SIZE]
    __attribute__((section(".dma_buffer"), aligned(32)));

/******************************变量声明******************************/
/* 保存DBUS使用的UART句柄，供DMA回调判断来源。 */
static UART_HandleTypeDef *s_dbus_uart = NULL;
static volatile uint8_t s_dbus_last_completed_buffer = 0xFFU; //表示还没有任何缓冲区接受完成
static volatile uint32_t s_dbus_m0_complete_count = 0U;
static volatile uint32_t s_dbus_m1_complete_count = 0U;
static volatile uint32_t s_dbus_total_complete_count = 0U;
static volatile uint32_t s_dbus_dma_error_count = 0U;
static  DR16_Data_t s_dbus_data;

/******************************回调声明******************************/
/* DMA回调函数只在DBUS.c内部使用。 */
static void DR16_DmaTransferComplete(DMA_HandleTypeDef *hdma);
static void DR16_DmaError(DMA_HandleTypeDef *hdma);
static bool DR16_DecodeFrame(const uint8_t *frame, DR16_Data_t *output);

/**
 * @brief 启动UART硬件DMA双缓冲接收。
 * @param huart DBUS所使用的UART句柄，本工程传入&huart5。
 * @return HAL_OK表示启动成功；HAL_BUSY表示UART或DMA正在工作；
 *         HAL_ERROR表示参数或DMA启动失败。
 */
HAL_StatusTypeDef DR16_Init(UART_HandleTypeDef *huart)
{
    HAL_StatusTypeDef status ;

    /*
   * UART句柄和RX DMA句柄必须有效。
   * hdmarx由CubeMX生成的__HAL_LINKDMA()连接到UART。
   */
    if ((huart == NULL) || (huart->hdmarx == NULL))
    {
        return HAL_ERROR;
    }
    /*
     * 防止重复调用DR16_Init()。
     * DMA运行期间重新配置地址和DBM位会破坏当前传输。
     */
    if ((huart->RxState != HAL_UART_STATE_READY) ||
        (huart->hdmarx->State != HAL_DMA_STATE_READY))
    {
        return HAL_BUSY;
    }

    memset(s_dbus_rx_buffer,0,sizeof(s_dbus_rx_buffer)) ;
    memset(&s_dbus_data, 0, sizeof(s_dbus_data));

    //复位硬件双缓冲的一些调试变量
    s_dbus_uart = huart;
    s_dbus_last_completed_buffer = 0xFFU;
    s_dbus_m0_complete_count = 0U;
    s_dbus_m1_complete_count = 0U;
    s_dbus_total_complete_count = 0U;
    s_dbus_dma_error_count = 0U;

    /*
     * 补充UART HAL的接收状态。
     * 因为我们直接调用DMA扩展接口，没有经过
     * HAL_UARTEx_ReceiveToIdle_DMA()，这些成员需要自行设置。
     */
    huart->pRxBuffPtr = &s_dbus_rx_buffer[0][0];
    huart->RxXferSize = RC_FRAME_LENGTH;
    huart->RxXferCount = RC_FRAME_LENGTH;
    huart->ErrorCode = HAL_UART_ERROR_NONE;
    huart->RxState = HAL_UART_STATE_BUSY_RX;
    huart->ReceptionType = HAL_UART_RECEPTION_TOIDLE;
    huart->RxEventType = HAL_UART_RXEVENT_TC;

    /*
     * Memory 0完成时调用XferCpltCallback；
     * Memory 1完成时调用XferM1CpltCallback。
     * 半传输回调设为NULL，因此不会产生9字节事件。
     */
    huart->hdmarx->XferCpltCallback = DR16_DmaTransferComplete;
    huart->hdmarx->XferM1CpltCallback = DR16_DmaTransferComplete;
    huart->hdmarx->XferHalfCpltCallback = NULL;
    huart->hdmarx->XferM1HalfCpltCallback = NULL;
    huart->hdmarx->XferErrorCallback = DR16_DmaError;
    huart->hdmarx->XferAbortCallback = NULL;

    /*
    * 启动硬件双缓冲：
    * SrcAddress       = UART5接收寄存器RDR
    * DstAddress       = Memory 0
    * SecondMemAddress = Memory 1
    * DataLength       = 每个缓冲区接收18字节
    */
    status = HAL_DMAEx_MultiBufferStart_IT(
        huart->hdmarx,
        (uint32_t)&huart->Instance->RDR,
        (uint32_t)&s_dbus_rx_buffer[0][0],
        (uint32_t)&s_dbus_rx_buffer[1][0],
        RC_FRAME_LENGTH);

    if (status != HAL_OK)
    {
        huart->RxState = HAL_UART_STATE_READY;
        huart->ReceptionType = HAL_UART_RECEPTION_STANDARD;
        s_dbus_uart = NULL;
        return status;
    }

    /* 清除启动前可能已经存在的UART空闲标志。 */
    __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_IDLEF);
    /* 开启偶校验错误、UART线路错误和空闲线路中断。 */
    __HAL_UART_ENABLE_IT(huart, UART_IT_PE);
    __HAL_UART_ENABLE_IT(huart, UART_IT_ERR);
    __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);
    /*
     * 设置DMAR后，UART5每收到一个字节才会向DMA发出请求。
     * 放在最后开启，避免DMA配置尚未完成时数据就开始进入。
     */
    SET_BIT(huart->Instance->CR3, USART_CR3_DMAR);

    return HAL_OK;
}

/**
 * @brief DMA硬件双缓冲完成一帧后的统一回调。
 * @param hdma 产生本次传输完成中断的DMA句柄。
 */
static void DR16_DmaTransferComplete(DMA_HandleTypeDef *hdma)
{
    uint8_t completed_buffer;

    if ((s_dbus_uart == NULL) || (hdma != s_dbus_uart->hdmarx))
    {
        return;
    }
    /*
     * CT表示DMA当前正在写入的目标：
     * CT = 0：当前正在写M0，因此刚完成的是M1。
     * CT = 1：当前正在写M1，因此刚完成的是M0。
     */
    if ((((DMA_Stream_TypeDef *)hdma->Instance)->CR & DMA_SxCR_CT) == 0U)
    {
        completed_buffer = 1U;
        s_dbus_m1_complete_count++;
    }
    else
    {
        completed_buffer = 0U;
        s_dbus_m0_complete_count++;
    }

    s_dbus_last_completed_buffer = completed_buffer;
    s_dbus_total_complete_count++;

    //接受数组是二维数组，行对应两个缓冲区
    if (DR16_DecodeFrame(s_dbus_rx_buffer[completed_buffer],&s_dbus_data))
    {
        s_dbus_data.last_update_ms = HAL_GetTick();
        s_dbus_data.valid_frame_count ++;
    }
    else
    {
        s_dbus_data.invalid_frame_count ++;
    }
}

static void DR16_DmaError(DMA_HandleTypeDef *hdma)
{

    if ( (s_dbus_uart == NULL) || (hdma != s_dbus_uart->hdmarx) )
    {
        return;
    }
    s_dbus_dma_error_count ++;
}

/******************************协议解析******************************/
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