#include "UART_BSP.h"
#include <cstring>

#define UART_DCACHE_MAINTAIN 0

#if UART_DCACHE_MAINTAIN
#include "core_cm7.h"
static inline void dcache_clean(const void *addr, uint32_t len)   // 发送前：把 CPU 写入的数据刷到内存
{
    SCB_CleanDCache_by_Addr((uint32_t *)addr, len);
}
static inline void dcache_invalidate(const void *addr, uint32_t len)  // 接收后：丢弃缓存，强制从内存重读
{
    SCB_InvalidateDCache_by_Addr((uint32_t *)addr, len);
}
#else
static inline void dcache_clean(const void *, uint32_t) {}
static inline void dcache_invalidate(const void *, uint32_t) {}
#endif

// DMA 收发缓冲区 放 RAM_D2 使 DMA 可访问
static uint8_t RX_Buf[UART_MAX_INSTANCES][UART_DMA_RX_BUF_SIZE]
    __attribute__((section(".dma_buffer"), aligned(32)));
static uint8_t Tx_Buf[UART_MAX_INSTANCES][UART_TX_BUF_SIZE]
    __attribute__((section(".dma_buffer"), aligned(32)));

Uart *Uart::registry_[UART_MAX_INSTANCES] = {nullptr};
uint8_t Uart::registry_count_ = 0;

Uart::Uart(UART_HandleTypeDef *huart, bool use_dma) : huart_(huart), use_dma_(use_dma)
{
    if (registry_count_ < UART_MAX_INSTANCES)
    {
        DMA_Rx_Buf = RX_Buf[registry_count_];  // 分配缓冲区
        Gen_Tx_Buf = Tx_Buf[registry_count_];
        registry_[registry_count_++] = this;    // 注册实例
        registered_ = true;
    }
    // 实例超上限：不注册不分配，registered_ 保持 false，init/transmit 会拒绝工作
}

/**
 * @brief 初始化UART，按模式启动接收
 * @note DMA 模式使用 ReceiveToIdle(空闲中断)，非 DMA 模式使用单字节中断
 */
void Uart::init()
{
    if (!registered_)
    {
        return;    // 无效实例（超上限），不启动接收
    }

    if (use_dma_)
    {
        HAL_UARTEx_ReceiveToIdle_DMA(huart_, DMA_Rx_Buf, UART_DMA_RX_BUF_SIZE);
    }
    else
    {
        HAL_UART_Receive_IT(huart_, &IT_RX_Byte, 1);
    }
}

/**
 * @brief 发送数据
 * @param data 数据指针(会先拷入 RAM_D2 暂存，调用时无需考虑 DMA 可达性)
 * @param len 数据长度，最大 UART_TX_BUF_SIZE
 * @return false: 正在发送中 / 长度超限 / HAL 错误
 */
bool Uart::transmit(const uint8_t *data, uint16_t len)
{
    if (!registered_ || data == nullptr || len == 0 || len > UART_TX_BUF_SIZE)
    {
        return false;
    }

    if (get_Tx_busy())
        return false;

    memcpy(Gen_Tx_Buf, data, len);
    dcache_clean(Gen_Tx_Buf, len);

    HAL_StatusTypeDef state;
    if (use_dma_)
    {
        state = HAL_UART_Transmit_DMA(huart_, Gen_Tx_Buf, len);
    }
    else
    {
        state = HAL_UART_Transmit_IT(huart_, Gen_Tx_Buf, len);
    }

    if (state != HAL_OK)
    {
        return false;
    }

    return true;
}

/**
 * @brief 阻塞发送数据
 * @param timeout 超时时间，单位 ms
 */
bool Uart::transmit_blocking(const uint8_t *data, uint16_t len, uint32_t timeout)
{
    if (data == nullptr || len == 0)
    {
        return false;
    }
    return HAL_UART_Transmit(huart_, const_cast<uint8_t *>(data), len, timeout) == HAL_OK;
}

/**
 * @brief 从接收环形缓冲读取数据
 * @param read_buf 读取数据缓冲区
 * @param max_len 最大读取长度
 * @return 实际读取的字节数
 */
uint16_t Uart::read_bytes(uint8_t *read_buf, uint16_t max_len)
{
    uint16_t count = 0;
    while (count < max_len && rx_end != rx_begin)
    {
        read_buf[count++] = rx_ring_[rx_end];
        rx_end = (rx_end + 1) % UART_RX_RING_SIZE;
    }
    return count;
}

uint32_t Uart::get_Rx_drop_cnt() const
{
    return rx_drop_count;
}

/**
 * @brief 获取发送忙状态
 * @note 直接读 HAL 的 gState，DMA/IT 两种模式都适用
 */
bool Uart::get_Tx_busy() const
{
    return (huart_->gState == HAL_UART_STATE_BUSY_TX) ||
           (huart_->gState == HAL_UART_STATE_BUSY_TX_RX);
}

//========================== 中断处理 ============================

/**
 * @brief 处理DMA+空闲中断接收到的数据
 * @param size 本次DMA接收到的字节数
 * @note 将数据拷入环形缓冲后重启DMA接收
 */
void Uart::handleRxEvent(uint16_t size)
{
    if (size == 0)
    {
        HAL_UARTEx_ReceiveToIdle_DMA(huart_, DMA_Rx_Buf, UART_DMA_RX_BUF_SIZE);
        return;
    }

    dcache_invalidate(DMA_Rx_Buf, size);

    for (uint16_t i = 0; i < size; i++)
    {
        uint16_t next = (rx_begin + 1) % UART_RX_RING_SIZE;
        if (next == rx_end)    // 环形缓冲已满，丢弃剩余数据
        {
            rx_drop_count += size - i;
            break;
        }
        rx_ring_[rx_begin] = DMA_Rx_Buf[i];
        rx_begin = next;
    }

    HAL_UARTEx_ReceiveToIdle_DMA(huart_, DMA_Rx_Buf, UART_DMA_RX_BUF_SIZE);
}

/**
 * @brief 处理单字节中断接收(非DMA模式)
 */
void Uart::handleRxCplt()
{
    uint16_t next = (rx_begin + 1) % UART_RX_RING_SIZE;
    if (next == rx_end)
    {
        rx_drop_count++;
    }
    else
    {
        rx_ring_[rx_begin] = IT_RX_Byte;
        rx_begin = next;
    }

    HAL_UART_Receive_IT(huart_, &IT_RX_Byte, 1);
}

/**
 * @brief 处理发送完成
 * @note 忙状态由 HAL 的 gState 自动维护，无需手动清除；
 *       保留此函数作为扩展钩子（如发送完成后释放信号量 / 更新 FreeRTOS 事件标志，唤醒等待的任务）
 */
void Uart::handleTxCplt()
{
    // 忙状态由 HAL gState 自动维护
}

/**
 * @brief 处理UART错误（溢出/帧错误等），重启接收
 */
void Uart::handleError()
{
    if (use_dma_)
    {
        HAL_UARTEx_ReceiveToIdle_DMA(huart_, DMA_Rx_Buf, UART_DMA_RX_BUF_SIZE);
    }
    else
    {
        HAL_UART_Receive_IT(huart_, &IT_RX_Byte, 1);
    }
}

//========================== 中断分发 ============================

void Uart::dispatchRxEvent(UART_HandleTypeDef *huart, uint16_t size)
{
    for (uint8_t i = 0; i < registry_count_; i++)
    {
        if (registry_[i]->huart_ == huart)
        {
            registry_[i]->handleRxEvent(size);
            return;
        }
    }
}

void Uart::dispatchRxCplt(UART_HandleTypeDef *huart)
{
    for (uint8_t i = 0; i < registry_count_; i++)
    {
        if (registry_[i]->huart_ == huart)
        {
            registry_[i]->handleRxCplt();
            return;
        }
    }
}

void Uart::dispatchTxCplt(UART_HandleTypeDef *huart)
{
    for (uint8_t i = 0; i < registry_count_; i++)
    {
        if (registry_[i]->huart_ == huart)
        {
            registry_[i]->handleTxCplt();
            return;
        }
    }
}

void Uart::dispatchError(UART_HandleTypeDef *huart)
{
    for (uint8_t i = 0; i < registry_count_; i++)
    {
        if (registry_[i]->huart_ == huart)
        {
            registry_[i]->handleError();
            return;
        }
    }
}

//========================== HAL 回调 ============================

extern "C" void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    Uart::dispatchRxEvent(huart, size);
}

extern "C" void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    Uart::dispatchRxCplt(huart);
}

extern "C" void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    Uart::dispatchTxCplt(huart);
}

extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    Uart::dispatchError(huart);
}
