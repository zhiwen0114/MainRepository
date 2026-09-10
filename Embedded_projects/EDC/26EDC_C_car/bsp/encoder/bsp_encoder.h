/**
 ******************************************************************************
 * @file    bsp_encoder.h
 * @author  Xun Wei
 * @brief   底盘左右轮编码器BSP接口声明
 * @note    本文件属于 bsp 层，封装当前板卡PA24到PA27及GPIOA中断。
 *          移植到其他板卡时只需重新实现本BSP，module和application无需修改。
 ******************************************************************************
 */

#ifndef BSP_ENCODER_H
#define BSP_ENCODER_H

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief 清零左右轮编码器累计增量
 * @note 应在GPIOA编码器中断使能前调用，或由调用者保证不存在并发访问。
 */
void BSP_Encoder_Reset(void);

/**
 * @brief 处理GPIOA中当前待处理的编码器边沿中断
 * @note 本函数只能在GROUP1 GPIOA中断分支中调用，会持续取出并清除待处理中断。
 */
void BSP_Encoder_ProcessGPIOAInterrupt(void);

/**
 * @brief 原子取得并清零左右轮编码器累计增量
 * @param leftDelta 左轮PA24/PA25累计增量输出指针，不允许为空
 * @param rightDelta 右轮PA26/PA27累计增量输出指针，不允许为空
 * @retval true 快照成功
 * @retval false 任一输出指针为空，内部计数保持不变
 */
bool BSP_Encoder_GetAndClear(int32_t *leftDelta, int32_t *rightDelta);

#endif
