/**
 ******************************************************************************
 * @file    bsp_uart.h
 * @author  Xun Wei
 * @brief   UART RX DMA循环双缓冲接口声明
 * @date    2026-07-12
 * @note    本文件属于bsp层，用于收敛UART、DMA通道和接收中断差异。
 *          RX使用DMA整块接收和软件循环双缓冲，TX保持阻塞式发送。
 ******************************************************************************
 */

#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdint.h>

#include "zf_driver_uart.h"

#define BSP_UART_RX_BUFFER_SIZE 256U /**< 单个DMA接收缓冲区允许的最大长度，单位byte */
#define BSP_UART_RX_BUFFER_COUNT 2U  /**< DMA接收缓冲区数量，固定为ping/pong两块 */

/**
 * @brief UART BSP 接收通知回调函数类型
 * @note  回调在DMA整块接收完成中断中执行，不传递参数；上层应通过自己保存的实例指针访问完成缓冲区。
 */
typedef void (*BSP_UART_Rx_Callback_Func)(void);

/**
 * @brief UART BSP 返回状态
 */
typedef enum
{
    BSP_UART_STATUS_OK = 0U,      /**< 操作成功 */
    BSP_UART_STATUS_NULL = 1U,    /**< 指针参数为空 */
    BSP_UART_STATUS_INVALID = 2U, /**< 配置参数非法 */
    BSP_UART_STATUS_EMPTY = 3U    /**< 接收缓冲区为空 */
} BSP_UART_Status_e;

/**
 * @brief UART BSP 初始化配置单
 */
typedef struct
{
    uart_index_enum uart_index;         /**< UART 外设编号 */
    uint32_t baudrate;                  /**< 波特率，单位 bps */
    uart_tx_pin_enum tx_pin;            /**< MCU UART TX 引脚 */
    uart_rx_pin_enum rx_pin;            /**< MCU UART RX 引脚 */
    uint8_t dma_channel;                /**< RX使用的DMA通道，范围0..DMA_SYS_N_DMA_CHANNEL-1 */
    uint16_t rx_buffer_size;            /**< 单个DMA接收块长度，单位byte，范围1..BSP_UART_RX_BUFFER_SIZE */
    BSP_UART_Rx_Callback_Func callback; /**< DMA整块接收完成回调，可为空，BSP不拥有函数对象 */
} BSP_UART_Init_Config_s;

/**
 * @brief UART BSP 运行实例
 */
typedef struct BSP_UARTInstance
{
    uart_index_enum uart_index;                                                      /**< UART外设编号 */
    BSP_UART_Rx_Callback_Func callback;                                              /**< DMA整块接收完成回调，可为空 */
    volatile uint8_t rx_storage[BSP_UART_RX_BUFFER_COUNT * BSP_UART_RX_BUFFER_SIZE]; /**< ping/pong共用的连续DMA存储区 */
    volatile uint8_t* rx_buffer[BSP_UART_RX_BUFFER_COUNT];                           /**< ping/pong起始地址，仅指向实例内部rx_storage */
    uint16_t rx_buffer_size;                                                         /**< 单个DMA接收块长度，单位byte */
    uint8_t dma_channel;                                                             /**< 当前实例独占的DMA通道 */
    volatile uint8_t active_buffer_index;                                            /**< BASIC通道DMA当前写入缓冲区；FULL重复区域模式固定为0 */
    volatile uint8_t completed_buffer_index;                                         /**< 最近一次整块完成缓冲区，0为ping，1为pong */
    volatile uint8_t ready_buffer_mask;                                              /**< bit0/bit1非0表示对应缓冲区存在未逐字节读取的数据 */
    volatile uint8_t read_buffer_index;                                              /**< 非必需便捷接口当前逐字节读取的缓冲区编号 */
    volatile uint16_t read_offset;                                                   /**< 非必需便捷接口当前块内读取位置，单位byte */
    uint8_t is_registered;                                                           /**< 1表示已注册，0表示未注册 */
} BSP_UARTInstance;

/**
 * @brief  注册一个 UART BSP 实例
 * @param  config UART 初始化配置单
 * @retval 成功时返回实例指针，参数非法或指定 UART 已注册时返回空指针
 */
BSP_UARTInstance* BSP_UART_Register(const BSP_UART_Init_Config_s* config);

/**
 * @brief  处理指定 UART 的 RX DMA 整块完成中断
 * @param  uart_index 发生 RX DMA 整块完成事件的 UART 外设编号
 * @note   本函数由芯片 UART 中断向量在识别到 DMA_DONE_RX 后调用；
 *         FULL通道在完整双缓冲区域完成后按ping、pong顺序执行两次无参数回调。
 */
void BSP_UART_DMA_RX_IRQHandler(uart_index_enum uart_index);

/**
 * @brief  从 UART BSP 接收缓冲区读取一个原始字节
 * @param  instance UART BSP 运行实例指针
 * @param  data 原始字节输出指针
 * @retval BSP_UART_STATUS_OK 表示成功，BSP_UART_STATUS_EMPTY 表示暂无数据，其他值表示错误
 * @note   兼容接口：用于尚未迁移到整块回调的module按字节消费已完成DMA块；
 *         新module应优先在DMA回调中处理completed_buffer_index对应的缓冲区。
 */
uint8_t BSP_UART_Read_Byte(BSP_UARTInstance* instance, uint8_t* data);

/**
 * @brief  通过 UART BSP 发送一段数据
 * @param  instance UART BSP 运行实例指针
 * @param  data 待发送数据指针
 * @param  len 待发送数据长度，单位 byte
 * @retval BSP_UART_STATUS_OK 表示成功，其他值表示错误
 */
uint8_t BSP_UART_Write_Buffer(BSP_UARTInstance* instance, const uint8_t* data, uint16_t len);

/**
 * @brief  清空 UART BSP 接收缓冲区
 * @param  instance UART BSP 运行实例指针
 * @retval BSP_UART_STATUS_OK 表示成功，其他值表示错误
 * @note   本函数会短暂关闭全局中断，清空接收状态并从ping缓冲区重新启动DMA。
 */
uint8_t BSP_UART_Clear(BSP_UARTInstance* instance);

#endif /* BSP_UART_H */
