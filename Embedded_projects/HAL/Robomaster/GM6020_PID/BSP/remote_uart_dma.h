//
// Created by YZW on 2026/8/4.
//

/*
* 公共 UART/DMA 接收模块。
*
* 本模块只负责：
*   1. 保存 UART 句柄；
*   2. 配置 DMA 双缓冲接收；
*   3. 在一帧数据接收完成后调用协议回调；
*   4. 处理 DMA 接收停止和重新启动。
*/
#ifndef GM6020_PID_REMOTE_UART_DMA_H
#define GM6020_PID_REMOTE_UART_DMA_H


#include "main.h"
#include <stdbool.h>
#include <stdint.h>

#define REMOTE_UART_DMA_BUFFER_COUNT  2U

#define REMOTE_UART_DMA_SLOT_SIZE     32U

/**
 * @brief 一帧数据接收完成后的协议处理函数。
 * 该函数由 DMA 中断上下文调用，因此必须满足：
 *   1. 不能阻塞；
 *   2. 不能执行 printf 等耗时操作；
 *   3. 不能等待互斥锁；
 *   4. 不能长期保存 frame 指针；
 *   5. 必须在函数返回前完成所需的数据复制或解析。
 * @param frame
 *     指向已经接收完成的 DMA 缓冲区。
 *     该指针只在回调函数执行期间有效。
 * @param frame_length
 *     本次接收的帧长度，单位为字节。
 * @param context
 *     例如可以指向 DR16_Data_t 或 FS16X_SBUS_Data_t。
 */
typedef bool (*RemoteUartDma_FrameHandler_t)(
    const uint8_t *frame,
    uint16_t frame_length,
    void *context
);

/**
 * @brief 启动公共 UART DMA 接收。
 * @param frame_handler
 *     一帧接收完成后的协议处理函数，不能为 NULL。
 * @param context
 *     传递给 frame_handler 的协议状态指针，可以为 NULL。
 */
HAL_StatusTypeDef RemoteUartDma_Start(
    UART_HandleTypeDef *huart,
    uint16_t frame_length,
    RemoteUartDma_FrameHandler_t frame_handler,
    void *context
);

//停止DMA接收
HAL_StatusTypeDef RemoteUartDma_Stop(UART_HandleTypeDef *huart);

#endif //GM6020_PID_REMOTE_UART_DMA_H