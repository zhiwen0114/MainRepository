#include "quadrature_encoder.h"

#include <stdint.h>
#include <stdio.h>

static uint32_t failure_count = 0U;

static void Check_Delta(
    QuadratureEncoder_Channel_e channel,
    uint8_t levelA,
    uint8_t levelB,
    int8_t expected,
    const char *message)
{
    int8_t actual = QuadratureEncoder_DecodeEdge(channel, levelA, levelB);

    if (actual != expected) {
        failure_count++;
        printf("FAIL: %s, expected %d, actual %d\n", message, expected, actual);
    }
}

int main(void)
{
    Check_Delta(QUADRATURE_ENCODER_CHANNEL_A, 0U, 0U, 1, "A edge 00");
    Check_Delta(QUADRATURE_ENCODER_CHANNEL_A, 1U, 1U, 1, "A edge 11");
    Check_Delta(QUADRATURE_ENCODER_CHANNEL_A, 0U, 1U, -1, "A edge 01");
    Check_Delta(QUADRATURE_ENCODER_CHANNEL_A, 1U, 0U, -1, "A edge 10");

    Check_Delta(QUADRATURE_ENCODER_CHANNEL_B, 0U, 0U, -1, "B edge 00");
    Check_Delta(QUADRATURE_ENCODER_CHANNEL_B, 1U, 1U, -1, "B edge 11");
    Check_Delta(QUADRATURE_ENCODER_CHANNEL_B, 0U, 1U, 1, "B edge 01");
    Check_Delta(QUADRATURE_ENCODER_CHANNEL_B, 1U, 0U, 1, "B edge 10");

    Check_Delta(QUADRATURE_ENCODER_CHANNEL_B, 0U, 1U, 1, "forward 00 to 01");
    Check_Delta(QUADRATURE_ENCODER_CHANNEL_A, 1U, 1U, 1, "forward 01 to 11");
    Check_Delta(QUADRATURE_ENCODER_CHANNEL_B, 1U, 0U, 1, "forward 11 to 10");
    Check_Delta(QUADRATURE_ENCODER_CHANNEL_A, 0U, 0U, 1, "forward 10 to 00");

    Check_Delta(QUADRATURE_ENCODER_CHANNEL_A, 1U, 0U, -1, "reverse 00 to 10");
    Check_Delta(QUADRATURE_ENCODER_CHANNEL_B, 1U, 1U, -1, "reverse 10 to 11");
    Check_Delta(QUADRATURE_ENCODER_CHANNEL_A, 0U, 1U, -1, "reverse 11 to 01");
    Check_Delta(QUADRATURE_ENCODER_CHANNEL_B, 0U, 0U, -1, "reverse 01 to 00");

    Check_Delta((QuadratureEncoder_Channel_e)99, 0U, 0U, 0, "invalid channel");

    if (failure_count != 0U) {
        printf("quadrature encoder: %lu failures\n", (unsigned long)failure_count);
        return 1;
    }

    printf("quadrature encoder: all tests passed\n");
    return 0;
}
