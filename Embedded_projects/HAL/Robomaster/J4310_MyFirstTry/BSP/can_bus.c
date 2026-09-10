//
// Created by YZW on 2026/7/20.
//

#include "can_bus.h"

//s_ 前缀表示 static，即变量只允许在本文件内部使用。
static FDCAN_RxHeaderTypeDef s_rx_header;
static uint8_t s_rx_data[8];
static volatile uint32_t s_rx_count = 0; //接收计数

static CanBus_RxFrame s_latest_frame = {0};
static volatile bool s_rx_frame_valid = false;

/*
 * 配置标准帧接收过滤器
 */
HAL_StatusTypeDef CanBus_ConfigFilter(FDCAN_HandleTypeDef *hfdcan,uint32_t accepted_standard_id) {
    FDCAN_FilterTypeDef filter = {0};

    filter.IdType = FDCAN_STANDARD_ID; //标准帧11位标识符
    filter.FilterIndex = 0; //过滤器槽位标识

    /*
     * MASK 是 Mask Filter（掩码过滤）的缩写。
     * FilterID1 保存目标 ID，FilterID2 保存哪些 ID 位需要比较。
     */
    filter.FilterType = FDCAN_FILTER_MASK;

    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;  //匹配成功的帧进入rxfifo0

    filter.FilterID1 = accepted_standard_id;  //目标标准 ID

    filter.FilterID2 = 0x7FFU;  //掩码
    //(接收ID & 掩码) == (目标ID & 掩码)

    if (HAL_FDCAN_ConfigFilter(hfdcan, &filter) != HAL_OK) {
        return HAL_ERROR;
    }

    /*
     * 拒绝未被显式过滤器匹配的帧、扩展帧和远程帧。
     * 当前上面的标准过滤器会匹配所有标准数据帧。
     */
    if (HAL_FDCAN_ConfigGlobalFilter(
            hfdcan,
            FDCAN_REJECT,
            FDCAN_REJECT,
            FDCAN_REJECT_REMOTE,
            FDCAN_REJECT_REMOTE) != HAL_OK)
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}

/**
 * 启动 FDCAN 外设。
 * HAL_FDCAN_Init() 只完成寄存器和消息 RAM 初始化，
 * 并不会让 FDCAN 真正进入通信状态。
 */
HAL_StatusTypeDef CanBus_Start(FDCAN_HandleTypeDef *hfdcan) {
    if (HAL_FDCAN_Start(hfdcan) != HAL_OK) {
        return HAL_ERROR;
    }
    return HAL_OK;
}

HAL_StatusTypeDef CanBus_EnableRxNotification(FDCAN_HandleTypeDef *hfdcan) {
    if (HAL_FDCAN_ActivateNotification(
        hfdcan , FDCAN_IT_RX_FIFO0_NEW_MESSAGE , 0) != HAL_OK) {
        return HAL_ERROR;
    }  //HAL_FDCAN_ActivateNotification的第三个参数是缓冲区索引
    return HAL_OK;
}

/**
 *  FDCAN FIFO0 新消息接收回调。
 *
 * 本函数不是由 main() 主动调用，而是由 STM32 HAL 中断处理流程调用。
 * 收到新帧后，必须使用 HAL_FDCAN_GetRxMessage() 将帧从 FIFO0 取出。
 *
 * @param hfdcan      产生中断的 FDCAN 外设句柄。
 * @param rx_fifo0_its FIFO0 的中断标志集合，ITS 是 Interrupt Status 的缩写。
 */
void HAL_FDCAN_RxFifo0Callback(
    FDCAN_HandleTypeDef *hfdcan,
    uint32_t rx_fifo0_its )
{
    if (hfdcan->Instance != FDCAN1) {
        return;
    }
    /*
     * 一个中断状态参数中可以同时包含多个标志。
     * 使用按位与判断本次是否包含 FIFO0 新消息事件。
     */
    if ((rx_fifo0_its & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U)
    {
        return;
    }

    /*
     * 从硬件 FIFO0 读取一帧。
     * 读取成功后，硬件 FIFO 中的这一个元素会被释放。
     */
    if (HAL_FDCAN_GetRxMessage(
            hfdcan,
            FDCAN_RX_FIFO0,
            &s_rx_header,
            s_rx_data) != HAL_OK)
    {
        return;
    }

    //将HAL接收头中的标准ID复制到应用层快照。
    s_latest_frame.identifier = s_rx_header.Identifier;

    memcpy(s_latest_frame.data, s_rx_data, sizeof(s_latest_frame.data));
    s_rx_count++;  //成功读取后就增1次
    s_latest_frame.sequence = s_rx_count;
    s_rx_frame_valid = true;
}

/**
 * @brief 读取最近一次收到的CAN帧快照。
 *
 * 本函数通过短暂关闭中断，保证identifier、data和sequence
 * 来自同一帧，不会在复制过程中被FDCAN接收中断改写。
 */
bool CanBus_ReadLatestFrame(CanBus_RxFrame *frame) {

    if (frame == NULL)
    {
        return false;
    }
    /*
     * PRIMASK用于记录进入函数前的全局中断状态：
     * 0表示原本允许中断，1表示原本已经禁止中断。
     */
    uint32_t previous_primask = __get_PRIMASK();

    /*
     * 临界区开始。临界区表示一段不能被中断打断的代码。
     */
    __disable_irq();

    /*
     * 只有调用本函数前允许中断时，才重新开启中断。
     * 如果调用者原本就关闭了中断，这里不能擅自开启。
     */
    if (! s_rx_frame_valid )
    {
        if (previous_primask == 0U)
        {
            __enable_irq();
        }
        return false;
    }
    *frame = s_latest_frame;

    //临界区结束，恢复中断
    if (previous_primask == 0U)
    {
        __enable_irq();
    }
    return true;
}

/**
 * @brief 获取 CAN 接收计数。
 */
uint32_t CanBus_GetRxCount(void)
{
    return s_rx_count;
}



HAL_StatusTypeDef CanBus_SendStandardFrame(
    FDCAN_HandleTypeDef *hfdcan,
    uint32_t standard_id,
    const uint8_t data[8]) {

    FDCAN_TxHeaderTypeDef tx_header = {0};

    /*
     * 同时检查句柄和数据指针，防止访问无效内存。
     */
    if ((hfdcan == NULL) ||
        (data == NULL) ||
        (standard_id > 0x7FFU))
    {
        return HAL_ERROR;
    }

    tx_header.IdType = FDCAN_STANDARD_ID;
    tx_header.Identifier = standard_id;
    tx_header.TxFrameType = FDCAN_DATA_FRAME; // RTR 发数据
    tx_header.DataLength = FDCAN_DLC_BYTES_8;
    tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;  //错误状态指示

    /* 经典CAN没有CAN FD的数据段波特率切换。 */
    tx_header.BitRateSwitch = FDCAN_BRS_OFF;

    /* 明确选择经典CAN，而不是CAN FD。 */
    tx_header.FDFormat = FDCAN_CLASSIC_CAN;

    /* 当前不需要发送完成事件，因此不使用Tx Event FIFO。 */
    tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;

    /* Message Marker用于关联发送事件，当前未使用。 */
    tx_header.MessageMarker = 0U;

    /*
    * 本函数只是把帧放入硬件发送FIFO。
    * 真正的总线发送由FDCAN外设自动完成。
    */
    if (HAL_FDCAN_AddMessageToTxFifoQ(
            hfdcan,
            &tx_header,
            data) != HAL_OK)
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}