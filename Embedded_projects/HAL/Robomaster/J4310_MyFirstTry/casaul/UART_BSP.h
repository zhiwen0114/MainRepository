#ifndef __UART_BSP_H__
#define __UART_BSP_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "usart.h"

#ifdef __cplusplus
}
#endif

#define UART_MAX_INSTANCES   6    // 最大 UART 实例数量
#define UART_RX_RING_SIZE    256  // 接收环形缓冲区大小
#define UART_DMA_RX_BUF_SIZE 128  // DMA 接收缓冲区大小
#define UART_TX_BUF_SIZE     256  // DMA 发送暂存缓冲区大小

class Uart
{
public:
    explicit Uart(UART_HandleTypeDef *huart, bool use_dma = true);  // 构造函数，传入UART句柄，选择是否使用DMA

    void init();    // 初始化UART，按模式启动接收

    bool transmit(const uint8_t *data, uint16_t len);   // 发送数据(DMA/IT)，忙或超长返回 false
    bool transmit_blocking(const uint8_t *data, uint16_t len, uint32_t timeout); // 阻塞发送

    uint16_t read_bytes(uint8_t *out, uint16_t max_len);    // 从接收环形缓冲读取数据，返回实际读取长度
    uint32_t get_Rx_drop_cnt() const;                       // 获取接收丢字节计数
    bool get_Tx_busy() const;                               // 获取发送忙状态

    void handleRxEvent(uint16_t size);  // 处理DMA+空闲中断接收到的数据
    void handleRxCplt();                // 处理单字节中断接收
    void handleTxCplt();                // 处理发送完成
    void handleError();                 // 处理UART错误 重启接收

    static void dispatchRxEvent(UART_HandleTypeDef *huart, uint16_t size);  // 分发DMA空闲中断到对应实例
    static void dispatchRxCplt(UART_HandleTypeDef *huart);                  // 分发接收完成中断到对应实例
    static void dispatchTxCplt(UART_HandleTypeDef *huart);                  // 分发发送完成中断到对应实例
    static void dispatchError(UART_HandleTypeDef *huart);                   // 分发错误中断到对应实例

private:
    UART_HandleTypeDef *huart_;     // UART句柄
    bool use_dma_;                  // 是否使用DMA

    uint8_t *DMA_Rx_Buf = nullptr;   // DMA接收缓冲
    uint8_t *Gen_Tx_Buf = nullptr;   // IT/DMA通用发送暂存缓冲
    uint8_t IT_RX_Byte = 0;          // 非DMA模式单字节接收暂存
    bool registered_ = false;        // 是否注册成功

    uint8_t rx_ring_[UART_RX_RING_SIZE];   // 接收环形缓冲(CPU 访问，放 DTCM)
    volatile uint16_t rx_begin = 0;        // 环形缓冲写指针
    volatile uint16_t rx_end = 0;          // 环形缓冲读指针
    volatile uint32_t rx_drop_count = 0;   // 丢字节计数

    static Uart *registry_[UART_MAX_INSTANCES]; // 注册的Uart实例数组
    static uint8_t registry_count_;             // 注册的Uart实例数量
};

#endif /* __UART_BSP_H__ */
