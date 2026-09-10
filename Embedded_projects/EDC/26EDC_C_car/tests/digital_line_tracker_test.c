#include "digital_line_tracker.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>

static uint32_t failure_count = 0U;

static void Check_True(int condition, const char *message)
{
    if (!condition) {
        failure_count++;
        printf("FAIL: %s\n", message);
    }
}

static uint8_t Count_Active(uint8_t value)
{
    uint8_t count = 0U;

    while (value != 0U) {
        count += (uint8_t)(value & 1U);
        value >>= 1U;
    }
    return count;
}

static uint8_t Count_Segments(uint8_t value)
{
    uint8_t count = 0U;
    uint8_t previous = 0U;
    uint8_t bit;

    for (bit = 0U; bit < 8U; bit++) {
        uint8_t current = (uint8_t)((value >> bit) & 1U);
        if ((current != 0U) && (previous == 0U)) {
            count++;
        }
        previous = current;
    }
    return count;
}

static uint8_t Reverse_Bits(uint8_t value)
{
    uint8_t reversed = 0U;
    uint8_t bit;

    for (bit = 0U; bit < 8U; bit++) {
        reversed |= (uint8_t)(((value >> bit) & 1U) << (7U - bit));
    }
    return reversed;
}

static void Check_Fixed_Case(
    uint8_t activeSensors,
    DigitalLineTracker_Line_Status_e expectedStatus,
    float expectedPosition,
    uint8_t expectedCount,
    uint8_t expectedSegments)
{
    DigitalLineTracker_Result_s result = {0};
    uint8_t status = DigitalLineTracker_Decode(activeSensors, &result);

    Check_True(status == DIGITAL_LINE_TRACKER_STATUS_OK, "fixed case decode call");
    Check_True(result.status == expectedStatus, "fixed case status");
    Check_True(result.active_count == expectedCount, "fixed case active count");
    Check_True(result.segment_count == expectedSegments, "fixed case segment count");
    Check_True(fabsf(result.position - expectedPosition) < 0.0001f, "fixed case position");
}

int main(void)
{
    uint16_t pattern;

    Check_True(
        DigitalLineTracker_Decode(0U, NULL) == DIGITAL_LINE_TRACKER_STATUS_NULL,
        "null output rejected");

    Check_Fixed_Case(0x80U, DIGITAL_LINE_TRACKER_LINE_VALID, -3.5f, 1U, 1U);
    Check_Fixed_Case(0x01U, DIGITAL_LINE_TRACKER_LINE_VALID, 3.5f, 1U, 1U);
    Check_Fixed_Case(0x18U, DIGITAL_LINE_TRACKER_LINE_VALID, 0.0f, 2U, 1U);
    Check_Fixed_Case(0x60U, DIGITAL_LINE_TRACKER_LINE_VALID, -2.0f, 2U, 1U);
    Check_Fixed_Case(0x00U, DIGITAL_LINE_TRACKER_LINE_LOST, 0.0f, 0U, 0U);
    Check_Fixed_Case(0xFFU, DIGITAL_LINE_TRACKER_LINE_ALL_ACTIVE, 0.0f, 8U, 1U);
    Check_Fixed_Case(0x81U, DIGITAL_LINE_TRACKER_LINE_DISCONTINUOUS, 0.0f, 2U, 2U);

    for (pattern = 0U; pattern <= 0xFFU; pattern++) {
        DigitalLineTracker_Result_s result = {0};
        DigitalLineTracker_Result_s mirrored = {0};
        uint8_t activeSensors = (uint8_t)pattern;
        uint8_t expectedSegments = Count_Segments(activeSensors);

        Check_True(
            DigitalLineTracker_Decode(activeSensors, &result) ==
                DIGITAL_LINE_TRACKER_STATUS_OK,
            "exhaustive decode call");
        Check_True(result.active_count == Count_Active(activeSensors), "exhaustive active count");
        Check_True(result.segment_count == expectedSegments, "exhaustive segment count");
        Check_True((result.position >= -3.5f) && (result.position <= 3.5f), "position bounds");

        if (activeSensors == 0x00U) {
            Check_True(result.status == DIGITAL_LINE_TRACKER_LINE_LOST, "lost status");
        } else if (activeSensors == 0xFFU) {
            Check_True(result.status == DIGITAL_LINE_TRACKER_LINE_ALL_ACTIVE, "all active status");
        } else if (expectedSegments > 1U) {
            Check_True(result.status == DIGITAL_LINE_TRACKER_LINE_DISCONTINUOUS, "discontinuous status");
        } else {
            Check_True(result.status == DIGITAL_LINE_TRACKER_LINE_VALID, "valid status");
        }

        (void)DigitalLineTracker_Decode(Reverse_Bits(activeSensors), &mirrored);
        Check_True(result.status == mirrored.status, "mirror status");
        Check_True(fabsf(result.position + mirrored.position) < 0.0001f, "mirror position");
    }

    if (failure_count != 0U) {
        printf("digital line tracker: %lu failures\n", (unsigned long)failure_count);
        return 1;
    }

    printf("digital line tracker: all tests passed\n");
    return 0;
}
