#ifndef VOFA_PARAMETER_H
#define VOFA_PARAMETER_H

/**
 * @file vofa_parameter.h
 * @brief VOFA+通过UART发送ASCII文本并在线修改float参数的接口。
 *
 * 一条命令格式为“变量名=数值”，并以换行符结束，例如：
 *
 *     OKP=25\n
 *     IKI=0.8\n
 *
 * ASCII是常用文本编码；UART是Universal Asynchronous Receiver/Transmitter
 * （通用异步收发器）的缩写。本模块只负责接收、解析和限幅，不依赖PID，
 * 因此也可以用于目标位置、限幅值等其他float变量。
 */

#include "../Core/Inc/main.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * 一条命令允许的最大字符数，包括末尾的字符串结束符'\0'。
 * 当前PID命令通常不到16字节，32字节留有余量，同时避免占用过多RAM。
 */
#define VOFA_PARAMETER_LINE_CAPACITY 32U

/**
 * @brief 一个可由VOFA+修改的float变量绑定项。
 *
 * Binding表示“绑定”：把文本命令名称与主程序中的变量地址关联起来。
 */
typedef struct
{
    const char *name;   /**< 命令名称，例如"OKP"；名称区分大小写。 */
    float *value;       /**< 被修改变量的地址，例如&cascade_pid.outer.kp。 */
    float min_value;    /**< 允许写入的最小值，防止错误命令产生危险参数。 */
    float max_value;    /**< 允许写入的最大值。 */
} VofaParameter_Binding;

/**
 * @brief 文本参数接收器的运行状态。
 *
 * 接收中断只把字符放入line_buffer并设置line_ready；主循环调用
 * VofaParameter_Process后才执行字符串解析和变量写入，避免中断执行过久。
 */
typedef struct
{
    UART_HandleTypeDef *huart;                    /**< 接收命令所使用的UART。 */
    const VofaParameter_Binding *bindings;        /**< 变量绑定表。 */
    size_t binding_count;                         /**< 绑定表中的项目数量。 */

    uint8_t rx_byte;                              /**< HAL单字节中断接收缓冲。 */
    char line_buffer[VOFA_PARAMETER_LINE_CAPACITY]; /**< 正在接收的一行文本。 */
    volatile uint16_t write_index;                /**< 下一字符写入位置。 */
    volatile bool line_ready;                     /**< true表示已收到完整换行命令。 */
    volatile bool line_overflow;                  /**< true表示本行超过缓冲区容量。 */

    uint32_t accepted_count;                      /**< 已成功应用的命令数量。 */
    uint32_t rejected_count;                      /**< 格式、名称或范围错误数量。 */
    uint32_t overflow_count;                      /**< 接收文本过长的数量。 */
    uint32_t uart_error_count;                    /**< HAL报告UART错误的数量。 */
} VofaParameter_Receiver;

/**
 * @brief 初始化接收器并启动UART单字节中断接收。
 * @param receiver 接收器实例，生命周期必须覆盖整个接收过程。
 * @param huart 已由CubeMX初始化且已开启全局中断的UART句柄。
 * @param bindings 变量绑定表。
 * @param binding_count 绑定表项目数量。
 * @return HAL_OK表示接收已启动；HAL_ERROR表示参数无效；其他值来自HAL。
 *
 * 当前简化实现一次只支持一个VofaParameter_Receiver实例。
 */
HAL_StatusTypeDef VofaParameter_Start(
    VofaParameter_Receiver *receiver,
    UART_HandleTypeDef *huart,
    const VofaParameter_Binding *bindings,
    size_t binding_count);

/**
 * @brief 在主循环中解析并应用一条已经接收完成的命令。
 * @param receiver 已初始化的接收器。
 * @return true表示本次成功修改了一个变量；没有新命令或命令无效时返回false。
 *
 * 本函数不会阻塞等待串口数据，应在while(1)中反复调用。
 */
bool VofaParameter_Process(VofaParameter_Receiver *receiver);

/**
 * @brief 转发HAL单字节接收完成回调。
 *
 * 主程序的HAL_UART_RxCpltCallback必须调用本函数。函数负责收集字符，
 * 遇到'\n'时结束一条命令，并立即启动下一字节接收。
 */
void VofaParameter_RxCpltCallback(UART_HandleTypeDef *huart);

/**
 * @brief 转发HAL UART错误回调并恢复接收。
 *
 * 主程序的HAL_UART_ErrorCallback必须调用本函数，避免偶发噪声或Overrun
 * （接收溢出）发生后UART永远停止接收。
 */
void VofaParameter_ErrorCallback(UART_HandleTypeDef *huart);

#endif /* VOFA_PARAMETER_H */
