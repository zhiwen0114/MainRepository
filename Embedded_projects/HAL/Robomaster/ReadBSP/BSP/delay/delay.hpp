#ifndef DELAY_HPP
#define DELAY_HPP

#include <cstdint>

extern "C"
{
#include "main.h"
}

/**
 * @brief 基于time_base的微秒级延时
 * 用法：
 *   delay::init(TIM2);
 *   delay::us(150);
 *   delay::ms(80);
 */
namespace delay
{
    using bspTimerTypeDef = TIM_TypeDef;

    // 时基定时器
    inline bspTimerTypeDef *time_base = nullptr;

    inline void init(TIM_TypeDef *tim)
    {
        if (tim == nullptr) //检查 TIM2 是否为空
            Error_Handler();

        time_base = tim; //把 TIM2 保存到 time_base
    }

    // 获取当前时间戳（微秒）
    inline uint64_t now()
    {
        // 读两次 HAL_GetTick() 防溢出，中间夹一次 CNT 读微秒
        const uint32_t ms1 = HAL_GetTick();

        uint32_t us = time_base->CNT;

        const uint32_t ms2 = HAL_GetTick();

        if (ms1 != ms2)
            us = time_base->CNT; // 发生了翻转，重读
        //简单的一致性读取办法
        return static_cast<uint64_t>(ms2) * 1000 + us;
    }

    // 阻塞等待微秒
    inline void wait(const uint32_t us)
    {
        if (time_base == nullptr)
            Error_Handler();

        const uint64_t deadline = now() + us;

        while (now() < deadline);
    }

    // 毫秒等待
    inline void ms(const uint32_t ms)
    {
        wait(ms * 1000);
    }

    // 微秒等待
    inline void us(const uint32_t us)
    {
        wait(us);
    }
} // namespace delay

#endif
