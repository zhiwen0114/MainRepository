#ifndef BLE_SERVICE_H
#define BLE_SERVICE_H

/*
 * 文件名：ble_service.h
 *
 * 文件定位：
 *   JDY-23 蓝牙服务层对外接口。
 *
 * 本模块对外只暴露初始化、周期任务、串口接收事件、串口错误事件四类入口。
 * 它不直接修改头盔灯光、IMU 或雷达状态。
 */

#include "stm32g4xx_hal.h"

#include <stdbool.h>
#include <stdint.h>

/*
 * JDY-23 蓝牙服务模块。
 *
 * 使用方式：
 *   1. CubeMX 中配置好 JDY-23 所在串口，例如 USART3。
 *   2. CubeMX 中配置好电脑调试串口，例如 USART2。
 *   3. main.c 初始化外设后调用 BleService_Init(&huart3, &huart2)。
 *   4. while(1) 中持续调用 BleService_Task()。
 */

/* Phone -> MCU：手机通过蓝牙发给主控的单字节命令。 */
#define BLE_FROM_PHONE_SEPARATION_FAR    0x1DU

/* MCU -> Phone：主控通过蓝牙回传给手机的单字节命令。 */
#define BLE_TO_PHONE_SOS_NEED_HELP       0x1CU

/*
 * 初始化蓝牙服务。
 *
 * ble_uart:
 *   连接 JDY-23 的 UART 句柄。
 *
 * debug_uart:
 *   连接电脑调试串口的 UART 句柄，用于打印 AT 指令和接收到的数据。
 */
void BleService_Init(UART_HandleTypeDef *ble_uart, UART_HandleTypeDef *debug_uart);

/*
 * 蓝牙服务主任务。
 *
 * 调用位置：
 *   while(1) 中周期调用。
 *
 * 内部行为：
 *   如果串口 IDLE 回调已经产生接收事件，就解析 DMA 缓冲区并重启接收。
 */
void BleService_Task(void);

/*
 * 从蓝牙命令队列读取一条命令。
 *
 * cmd:
 *   输出参数，读取成功时写入手机发来的单字节命令。
 *
 * 返回 true:
 *   成功读到命令。
 *
 * 返回 false:
 *   队列为空或参数为空。
 */
bool BleService_ReadCommand(uint8_t *cmd);

/*
 * 使用 USART3 TX DMA 向手机发送一个单字节命令。
 *
 * 当前用于：
 *   摔倒后语音助手确认“需要帮助”时，主控向手机发送 0x1C。
 *
 * 返回 true:
 *   DMA 已经成功启动。
 *
 * 返回 false:
 *   蓝牙串口未初始化，或上一字节 DMA 还没发送完成。
 */
bool BleService_SendCommandDma(uint8_t cmd);

/*
 * 串口 ReceiveToIdle 事件入口。
 *
 * 由 HAL_UARTEx_RxEventCallback() 分发调用。
 */
void BleService_OnRxEvent(UART_HandleTypeDef *huart, uint16_t size);

/*
 * 串口 DMA 发送完成事件入口。
 *
 * 由 HAL_UART_TxCpltCallback() 分发调用，用于清除蓝牙 TX busy 状态。
 */
void BleService_OnTxComplete(UART_HandleTypeDef *huart);

/*
 * 串口错误事件入口。
 *
 * 由 HAL_UART_ErrorCallback() 分发调用，用于恢复蓝牙 DMA 接收。
 */
void BleService_OnUartError(UART_HandleTypeDef *huart);

#endif
