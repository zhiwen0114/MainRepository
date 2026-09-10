/**
 ******************************************************************************
 * @file    digital_line_tracker.c
 * @author  Xun Wei
 * @brief   八路数字循迹位置解算模块实现
 ******************************************************************************
 */

#include "digital_line_tracker.h"

#include <stddef.h>

static const float digital_line_tracker_position[8] = {
    -3.5f, -2.5f, -1.5f, -0.5f, 0.5f, 1.5f, 2.5f, 3.5f}; /**< X1到X8的固定位置 */

uint8_t DigitalLineTracker_Decode(
    uint8_t activeSensors,
    DigitalLineTracker_Result_s *result)
{
    float position_sum = 0.0f;
    uint8_t previous_active = 0U;
    uint8_t index;

    if (result == NULL) {
        return DIGITAL_LINE_TRACKER_STATUS_NULL;
    }

    result->active_sensors = activeSensors;
    result->active_count = 0U;
    result->segment_count = 0U;
    result->position = 0.0f;

    for (index = 0U; index < 8U; index++) {
        uint8_t current_active =
            ((activeSensors & (uint8_t)(1U << (7U - index))) != 0U) ? 1U : 0U;

        if (current_active != 0U) {
            position_sum += digital_line_tracker_position[index];
            result->active_count++;
            if (previous_active == 0U) {
                result->segment_count++;
            }
        }
        previous_active = current_active;
    }

    if (result->active_count == 0U) {
        result->status = DIGITAL_LINE_TRACKER_LINE_LOST;
        return DIGITAL_LINE_TRACKER_STATUS_OK;
    }

    result->position = position_sum / (float)result->active_count;
    if (result->active_count == 8U) {
        result->status = DIGITAL_LINE_TRACKER_LINE_ALL_ACTIVE;
    } else if (result->segment_count > 1U) {
        result->status = DIGITAL_LINE_TRACKER_LINE_DISCONTINUOUS;
    } else {
        result->status = DIGITAL_LINE_TRACKER_LINE_VALID;
    }

    return DIGITAL_LINE_TRACKER_STATUS_OK;
}
