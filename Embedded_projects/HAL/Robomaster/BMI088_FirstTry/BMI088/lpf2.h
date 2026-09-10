//
// Created by YZW on 2026/8/3.
//

#ifndef IMU_LPF2_H
#define IMU_LPF2_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

    /**
     * @brief 单通道二阶 IIR 低通滤波器状态。
     *
     * x1、x2 保存前两次输入；
     * y1、y2 保存前两次输出；
     * b0、b1、b2、a1、a2 为归一化后的滤波器系数。
     */
    typedef struct
    {
        float b0;
        float b1;
        float b2;
        float a1;
        float a2;

        float x1;
        float x2;
        float y1;
        float y2;

        uint8_t initialized;
    } Lpf2Filter;

    /**
     * @brief 初始化一个二阶低通滤波器。
     */
    void Lpf2_Init(Lpf2Filter *filter,
                    float b0,
                    float b1,
                    float b2,
                    float a1,
                    float a2);

    /**
     * @brief 清空历史状态，并将输出初始化为指定值。
     */
    void Lpf2_Reset(Lpf2Filter *filter, float initial_value);

    /**
     * @brief 输入一个采样点并返回滤波结果。
     */
    float Lpf2_Update(Lpf2Filter *filter, float input);

#ifdef __cplusplus
}
#endif

#endif