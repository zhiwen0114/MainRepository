#include "emm_stepper_protocol.h"

#include <stdint.h>
#include <stdio.h>

static uint32_t failure_count = 0U;

static void Check_True(bool condition, const char *message)
{
    if (!condition) {
        failure_count++;
        printf("FAIL: %s\n", message);
    }
}

static void Check_Frame(const EmmStepper_Frame_s *frame,
                        const uint8_t *expected,
                        uint8_t expected_length,
                        const char *message)
{
    uint8_t index;

    if (frame->length != expected_length) {
        failure_count++;
        printf("FAIL: %s length\n", message);
        return;
    }

    for (index = 0U; index < expected_length; index++) {
        if (frame->data[index] != expected[index]) {
            failure_count++;
            printf("FAIL: %s byte %u\n", message, (unsigned int)index);
            return;
        }
    }
}

static void Check_CommandFrames(void)
{
    EmmStepper_Frame_s frame = {0};
    const uint8_t enable[] = {0xE0U, 0xF3U, 0x01U};
    const uint8_t reverse_run[] = {0xE1U, 0xF6U, 0xDAU};
    const uint8_t stop[] = {0xE2U, 0xF7U};
    const uint8_t move[] = {0xE0U, 0xFDU, 0x00U, 0x0CU, 0x80U};
    const uint8_t read_input_pulses[] = {0xE0U, 0x33U};
    const uint8_t read_position[] = {0xE0U, 0x36U};
    const uint8_t read_position_error[] = {0xE0U, 0x39U};

    Check_True(EmmStepperProtocol_BuildEnable(0xE0U, true, &frame),
               "build enable");
    Check_Frame(&frame, enable, 3U, "enable frame");

    Check_True(EmmStepperProtocol_BuildRun(
                   0xE1U,
                   EMM_STEPPER_DIRECTION_REVERSE,
                   0x5AU,
                   &frame),
               "build reverse run");
    Check_Frame(&frame, reverse_run, 3U, "reverse run frame");

    Check_True(EmmStepperProtocol_BuildStop(0xE2U, &frame),
               "build stop");
    Check_Frame(&frame, stop, 2U, "stop frame");

    /* 16细分时0x0C80等于3200脉冲，和手册一圈示例完全一致。 */
    Check_True(EmmStepperProtocol_BuildMove(
                   0xE0U,
                   EMM_STEPPER_DIRECTION_FORWARD,
                   0U,
                   0x0C80U,
                   &frame),
               "build move");
    Check_Frame(&frame, move, 5U, "move frame");

    Check_True(EmmStepperProtocol_BuildRead(
                   0xE0U,
                   EMM_STEPPER_READ_INPUT_PULSES,
                   &frame),
               "build read input pulses");
    Check_Frame(&frame,
                read_input_pulses,
                2U,
                "read input pulses frame");

    Check_True(EmmStepperProtocol_BuildRead(
                   0xE0U,
                   EMM_STEPPER_READ_REAL_POSITION,
                   &frame),
               "build read position");
    Check_Frame(&frame, read_position, 2U, "read position frame");

    Check_True(EmmStepperProtocol_BuildRead(
                   0xE0U,
                   EMM_STEPPER_READ_POSITION_ERROR,
                   &frame),
               "build read position error");
    Check_Frame(&frame,
                read_position_error,
                2U,
                "read position error frame");
}

static void Check_InvalidArguments(void)
{
    EmmStepper_Frame_s frame = {0};

    Check_True(!EmmStepperProtocol_BuildStop(0xDFU, &frame),
               "reject address below E0");
    Check_True(!EmmStepperProtocol_BuildRun(
                   0xE0U,
                   EMM_STEPPER_DIRECTION_FORWARD,
                   128U,
                   &frame),
               "reject speed above 127");
    Check_True(!EmmStepperProtocol_BuildRead(
                   0xE0U,
                   (EmmStepper_ReadCommand_e)0x31U,
                   &frame),
               "reject unknown read command");
}

static void Check_ResponseParsing(void)
{
    const uint8_t u8_response[] = {0xE0U, 0x01U};
    const uint8_t u16_response[] = {0xE0U, 0x12U, 0x34U};
    const uint8_t i16_response[] = {0xE0U, 0xFFU, 0x9CU};
    const uint8_t i32_response[] = {0xE0U, 0xFFU, 0xFFU, 0xFCU, 0x18U};
    uint8_t u8_value = 0U;
    uint16_t u16_value = 0U;
    int16_t i16_value = 0;
    int32_t i32_value = 0;

    Check_True(EmmStepperProtocol_ParseU8(
                   0xE0U, u8_response, 2U, &u8_value) &&
                   (u8_value == 1U),
               "parse u8 response");
    Check_True(EmmStepperProtocol_ParseU16(
                   0xE0U, u16_response, 3U, &u16_value) &&
                   (u16_value == 0x1234U),
               "parse big-endian u16 response");
    Check_True(EmmStepperProtocol_ParseI16(
                   0xE0U, i16_response, 3U, &i16_value) &&
                   (i16_value == -100),
               "parse big-endian i16 response");
    Check_True(EmmStepperProtocol_ParseI32(
                   0xE0U, i32_response, 5U, &i32_value) &&
                   (i32_value == -1000),
               "parse big-endian i32 response");
    Check_True(!EmmStepperProtocol_ParseU16(
                   0xE1U, u16_response, 3U, &u16_value),
               "reject response from another address");
}

int main(void)
{
    Check_CommandFrames();
    Check_InvalidArguments();
    Check_ResponseParsing();

    if (failure_count != 0U) {
        printf("emm stepper protocol: %u tests failed\n",
               (unsigned int)failure_count);
        return 1;
    }

    printf("emm stepper protocol: all tests passed\n");
    return 0;
}
