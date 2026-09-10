//
// Created by YZW on 2026/8/4.
//

#include "remote_uart_dma.h"
#include "string.h"

/*
 * 公共 UART/DMA 接收模块的 DMA 缓冲区。
 * 每个槽位固定为 32 字节：
 * 32 字节与 STM32H7 Cortex-M7 的 D-Cache Line 大小一致，
 * 可以避免两个 DMA 缓冲区共享同一条 Cache Line。
 */
static uint8_t s_remote_rx_buffer[REMOTE_UART_DMA_BUFFER_COUNT]
                                [REMOTE_UART_DMA_SLOT_SIZE]
    __attribute__((section(".dma_buffer"), aligned(32)));

/*
 * 当前公共接收模块只允许同时管理一个 UART。
 * 本工程只有一个遥控器接收串口 UART5，因此先使用静态状态。
 */
static UART_HandleTypeDef *s_remote_uart = NULL;
static uint16_t s_remote_frame_length = 0U;
static RemoteUartDma_FrameHandler_t s_remote_frame_handler = NULL;
static void *s_remote_context = NULL;
/*
 * 下面两个计数器暂时只用于调试器观察。
 * 后续如果需要，可以通过公共接口导出诊断信息。
 */
static volatile uint32_t s_remote_frame_count = 0U;
static volatile uint32_t s_remote_dma_error_count = 0U;


/**
 * @brief DMA硬件双缓冲完成一帧后的统一回调。
 * @param hdma 产生本次传输完成中断的DMA句柄。
 */
static void RemoteUartDma_TransferComplete(DMA_HandleTypeDef *hdma);
static void RemoteUartDma_Error(DMA_HandleTypeDef *hdma);
/**
 * @brief 清除公共接收模块的软件状态。
 */
static void RemoteUartDma_ResetState(void)
{
    s_remote_uart = NULL;
    s_remote_frame_length = 0U;
    s_remote_frame_handler = NULL;
    s_remote_context = NULL;
}

/**
 * @brief 启动公共 UART DMA 双缓冲接收。
 */
HAL_StatusTypeDef RemoteUartDma_Start(
    UART_HandleTypeDef *huart,
    uint16_t frame_length,
    RemoteUartDma_FrameHandler_t frame_handler,
    void *context
)
{
    HAL_StatusTypeDef status ;
    /*
     * 参数检查：
     * frame_length 必须放得进一个 DMA 槽位。
     */
    if ((huart == NULL) ||(huart->hdmarx == NULL) ||(frame_handler == NULL)
        ||(frame_length == 0U) ||(frame_length > REMOTE_UART_DMA_SLOT_SIZE))
    {
        return HAL_ERROR;
    }

    /*
     * 公共模块只有一个活动接收实例。
     * 如果已经启动过接收，禁止再次修改 DMA 目标地址。
     */
    if (s_remote_uart != NULL){return HAL_BUSY;}

    /*
    * UART 和 DMA 都必须处于空闲状态。防止重复调用DR16_Init()
    * hdmarx 是由 CubeMX 生成的 __HAL_LINKDMA()
    * 连接到 UART 句柄的 DMA 句柄。
    */
    if ((huart->RxState != HAL_UART_STATE_READY) ||
        (huart->hdmarx->State != HAL_DMA_STATE_READY)){return HAL_BUSY;}

    memset(s_remote_rx_buffer,0,sizeof(s_remote_rx_buffer));

    /*
     * 先保存软件配置，DMA 启动失败时再清除。
     */
    s_remote_uart = huart;
    s_remote_frame_length = frame_length;
    s_remote_frame_handler = frame_handler;
    s_remote_context = context;

    /*
    * 当前工程直接调用 DMA 扩展接口，
    * 没有调用 HAL_UARTEx_ReceiveToIdle_DMA()。
    *
    * 因此需要手动补充 UART HAL 内部的接收状态。
    */
    huart->pRxBuffPtr = &s_remote_rx_buffer[0][0];
    huart->RxXferSize = frame_length;
    huart->RxXferCount = frame_length;
    huart->ErrorCode = HAL_UART_ERROR_NONE;
    huart->RxState = HAL_UART_STATE_BUSY_RX;
    huart->ReceptionType = HAL_UART_RECEPTION_TOIDLE;
    huart->RxEventType = HAL_UART_RXEVENT_TC;

    /*
     * 配置 DMA 回调：
    * Memory 0完成时调用XferCpltCallback；
     * Memory 1完成时调用XferM1CpltCallback。
     * 半传输回调关闭，因为协议只需要完整帧。
     */
    huart->hdmarx->XferCpltCallback =RemoteUartDma_TransferComplete;
    huart->hdmarx->XferM1CpltCallback =RemoteUartDma_TransferComplete;
    huart->hdmarx->XferHalfCpltCallback = NULL;
    huart->hdmarx->XferM1HalfCpltCallback = NULL;
    huart->hdmarx->XferErrorCallback =RemoteUartDma_Error;
    huart->hdmarx->XferAbortCallback = NULL;

    /*
     * 启动 DMA 硬件双缓冲：
     * SrcAddress：
     *     UART5 的 RDR 接收寄存器。
     * DstAddress：
     *     Memory 0 的起始地址。
     * SecondMemAddress：
     *     Memory 1 的起始地址。
     * DataLength：
     *     每个缓冲区接收的字节数。
     */
    status = HAL_DMAEx_MultiBufferStart_IT(
        huart->hdmarx,
        (uint32_t)&huart->Instance->RDR,
        (uint32_t)&s_remote_rx_buffer[0][0],
        (uint32_t)&s_remote_rx_buffer[1][0],
        frame_length
    );

    if (status != HAL_OK)
    {
        huart->RxState = HAL_UART_STATE_READY;
        huart->ReceptionType = HAL_UART_RECEPTION_STANDARD;
        RemoteUartDma_ResetState();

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
 * @brief 停止公共 UART DMA 双缓冲接收。
 */
HAL_StatusTypeDef RemoteUartDma_Stop(UART_HandleTypeDef *huart)
{
    HAL_StatusTypeDef status;

    if ((huart == NULL) ||
            (huart != s_remote_uart))  //如果传入错误句柄，可能中止错误的 UART
    {
        return HAL_ERROR;
    }
    /*
     * HAL_UART_AbortReceive() 会停止 UART 接收，
     * 同时中止 UART 关联的 DMA 接收。
     */
    status = HAL_UART_AbortReceive(huart);
    if (status != HAL_OK)
    {
        return status;
    }
    huart->RxState = HAL_UART_STATE_READY;
    huart->ReceptionType = HAL_UART_RECEPTION_STANDARD;
    RemoteUartDma_ResetState();
    return HAL_OK;
}

static void RemoteUartDma_TransferComplete(DMA_HandleTypeDef *hdma)
{
    uint8_t completed_buffer;

    if ((s_remote_uart == NULL) ||
        (hdma != s_remote_uart->hdmarx) ||
        (s_remote_frame_handler == NULL))
    {
        return;
    }
    /*
     * CT表示DMA当前正在写入的目标：
     * CT = 0：当前正在写M0，因此刚完成的是M1。
     * CT = 1：当前正在写M1，因此刚完成的是M0。
     */
    if ((((DMA_Stream_TypeDef *)hdma->Instance)->CR & DMA_SxCR_CT) == 0U)
        {completed_buffer = 1U;}
    else{completed_buffer = 0U;}

    s_remote_frame_count++;

    /*
     * frame 指针只在本次回调执行期间有效。
     * 协议解析器必须在回调返回前完成解析或复制。
     */
    (void)s_remote_frame_handler(
    s_remote_rx_buffer[completed_buffer],
    s_remote_frame_length,
    s_remote_context
    );
}

//当前只记录错误，不在 DMA 错误中断内部重启。
static void RemoteUartDma_Error(DMA_HandleTypeDef *hdma)
{
    if ((s_remote_uart == NULL) ||
        (hdma != s_remote_uart->hdmarx))
    {
        return;
    }
    s_remote_dma_error_count++;
}