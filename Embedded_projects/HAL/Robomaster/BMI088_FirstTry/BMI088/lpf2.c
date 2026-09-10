//
// Created by YZW on 2026/8/3.
//

#include "lpf2.h"

#include <math.h>
#include <stddef.h>

void Lpf2_Init(Lpf2Filter *filter,
                float b0,
                float b1,
                float b2,
                float a1,
                float a2)
{
    if (filter == NULL)
    {
        return;
    }

    filter->b0 = b0;
    filter->b1 = b1;
    filter->b2 = b2;
    filter->a1 = a1;
    filter->a2 = a2;

    filter->x1 = 0.0f;
    filter->x2 = 0.0f;
    filter->y1 = 0.0f;
    filter->y2 = 0.0f;
    filter->initialized = 0U;
}

void Lpf2_Reset(Lpf2Filter *filter, float initial_value)
{
    if (filter == NULL)
    {
        return;
    }

    filter->x1 = initial_value;
    filter->x2 = initial_value;
    filter->y1 = initial_value;
    filter->y2 = initial_value;
    filter->initialized = 1U;
}

float Lpf2_Update(Lpf2Filter *filter, float input)
{
    if (filter == NULL)
    {
        return input;
    }

    /*
     * 第一帧直接建立历史状态，避免系统启动时从 0 逐渐爬升。
     */
    if (filter->initialized == 0U)
    {
        Lpf2_Reset(filter, input);
        return input;
    }

    if (!isfinite(input))
    {
        return filter->y1;
    }

    const float output =
        filter->b0 * input +
        filter->b1 * filter->x1 +
        filter->b2 * filter->x2 -
        filter->a1 * filter->y1 -
        filter->a2 * filter->y2;

    if (!isfinite(output))
    {
        Lpf2_Reset(filter, input);
        return input;
    }

    filter->x2 = filter->x1;
    filter->x1 = input;
    filter->y2 = filter->y1;
    filter->y1 = output;

    return output;
}