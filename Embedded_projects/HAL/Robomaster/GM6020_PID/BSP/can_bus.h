//
// Created by YZW on 2026/7/20.
//

#ifndef J4340_MYFIRSTTRY_CAN_BUS_H

#define J4340_MYFIRSTTRY_CAN_BUS_H

#include "../Core/Inc/main.h"

/**
 * @brief CAN总线接收帧的应用层快照。
 *
 * 该结构体不是FDCAN硬件FIFO本身，而是can_bus模块从中断内部
 * 缓冲区复制出来的数据，供主循环或电机协议模块读取。
 */

typedef struct {
    uint32_t identifier;//标识符
    uint8_t data[8];    //接收区字节
    uint32_t sequence;  //成功接收的帧序号，判断数据是否更新
}CanBus_RxFrame;


/**
 * @brief 读取最近一次收到的CAN帧快照。
 *
 * 本函数会把can_bus内部的接收数据复制到调用者提供的结构体中。
 * 当前步骤只声明接口，下一步再实现中断与主循环之间的安全复制。
 *
 * @param frame 用于保存接收帧副本的结构体地址。
 *
 * @return true表示已经取得有效接收帧；
 *         false表示参数无效或尚未收到任何帧。
 */
bool CanBus_ReadLatestFrame(CanBus_RxFrame* frame);

HAL_StatusTypeDef CanBus_ConfigFilter(FDCAN_HandleTypeDef *hfdcan,uint32_t accepted_standard_id);

HAL_StatusTypeDef CanBus_Start(FDCAN_HandleTypeDef *hfdcan);

/**
 *  开启 FIFO0 新消息接收中断。
 *
 * 当新的 CAN 数据帧进入 Rx FIFO0 时，FDCAN 外设会产生中断，
 * 随后 HAL 会调用 FIFO0 接收回调函数。
 *
 */
HAL_StatusTypeDef CanBus_EnableRxNotification(FDCAN_HandleTypeDef *hfdcan);


/**
 * @brief 获取已经成功读取的 CAN 帧数量。
 *
 * 该计数在 FIFO0 接收中断中增加，可用于判断 CAN 接收链路
 * 和中断回调是否正在正常工作。
 *
 * @return 从程序启动到当前时刻成功读取的 CAN 帧总数。
 */
uint32_t CanBus_GetRxCount(void);

/*
 * @b 发送标准帧
 */
HAL_StatusTypeDef CanBus_SendStandardFrame(
    FDCAN_HandleTypeDef *hfdcan,
    uint32_t standard_id,
    const uint8_t data[8]);
#endif //J4340_MYFIRSTTRY_CAN_BUS_H