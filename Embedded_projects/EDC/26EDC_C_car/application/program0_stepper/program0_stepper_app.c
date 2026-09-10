#include "program0_stepper_app.h"

#include "bsp_emm_stepper.h"
#include "water_pipe_axis.h"

#include <stddef.h>

/** @brief 当前台架电机地址，与驱动板UartAddr菜单保持一致。 */
#define PROGRAM0_STEPPER_ADDRESS          (0xE0U)

/** @brief 首次测试使用较低速度档，后续根据齿轮齿条实物再标定。 */
#define PROGRAM0_STEPPER_SPEED_LEVEL      (20U)

/**
 * @brief Key4每次按下发送100脉冲
 * @note 32细分、1.8度电机每圈为6400脉冲，因此100脉冲对应电机转动
 *       5.625度。齿轮齿条的毫米换算待实测标定，当前累计量使用脉冲数。
 */
#define PROGRAM0_STEPPER_STEP_PULSES      (100U)

/** @brief 点动应答后等待300 ms再接受下一条位置命令，避免驱动器忙时拒绝命令。 */
#define PROGRAM0_STEPPER_SETTLE_TICKS     (30U)

/**
 * @brief 当前机构中定义的水管上下方向
 * @note 当前实测下降使用FORWARD。若机构方向相反，必须同时交换下面两个方向。
 */
#define PROGRAM0_STEPPER_DOWN_DIRECTION EMM_STEPPER_DIRECTION_FORWARD
#define PROGRAM0_STEPPER_UP_DIRECTION EMM_STEPPER_DIRECTION_REVERSE

/** @brief 115200波特率下等待一个应答字节的最大轮询次数。 */
#define PROGRAM0_STEPPER_RX_TIMEOUT_LOOPS (100000U)

static Program0StepperStatus_s program0StepperStatus;

/** @brief 下一条位置命令的方向，由Key1或Key4请求设置。 */
static EmmStepper_Direction_e program0StepperPendingDirection;

/** @brief 下一条命令成功后写入软件位置的有符号增量。 */
static int16_t program0StepperPendingPositionDelta;

/** @brief 驱动器完成上一段点动前的剩余等待周期，单位10 ms。 */
static uint8_t program0StepperSettleTicks;

static bool Program0StepperApp_ReceiveAck(void)
{
    uint8_t response[2];
    uint8_t ack_value;

    if (!BspEmmStepper_Receive(response,
                               2U,
                               PROGRAM0_STEPPER_RX_TIMEOUT_LOOPS)) {
        return false;
    }

    /* 手册规定E0 01表示命令正确，地址或结果不一致都视为本次失败。 */
    return EmmStepperProtocol_ParseU8(PROGRAM0_STEPPER_ADDRESS,
                                      response,
                                      2U,
                                      &ack_value) &&
           (ack_value == 0x01U);
}

static bool Program0StepperApp_SendEnable(void)
{
    BspEmmStepper_ClearReceive();
    return BspEmmStepper_SetEnabled(PROGRAM0_STEPPER_ADDRESS, true) &&
           Program0StepperApp_ReceiveAck();
}

static bool Program0StepperApp_SendMove(void)
{
    BspEmmStepper_ClearReceive();
    return BspEmmStepper_Move(
               PROGRAM0_STEPPER_ADDRESS,
               program0StepperPendingDirection,
               PROGRAM0_STEPPER_SPEED_LEVEL,
               PROGRAM0_STEPPER_STEP_PULSES) &&
           Program0StepperApp_ReceiveAck();
}

/**
 * @brief 在软件限位内请求一次相对位置点动
 * @param direction 驱动器需要执行的实际旋转方向
 * @param position_delta 软件坐标增量；上升为正，下降为负
 */
static bool Program0StepperApp_RequestStep(
    EmmStepper_Direction_e direction,
    int16_t position_delta)
{
    int32_t next_position;

    if ((program0StepperStatus.running == 0U) ||
        (program0StepperStatus.stage != PROGRAM0_STEPPER_STAGE_ACTIVE) ||
        (program0StepperSettleTicks != 0U)) {
        return false;
    }

    next_position = program0StepperStatus.position_pulses + position_delta;
    if (!WaterPipeAxis_IsWithinHardLimit(next_position)) {
        return false;
    }

    /* 只登记请求，主循环下一控制周期才发送阻塞式UART事务。 */
    program0StepperPendingDirection = direction;
    program0StepperPendingPositionDelta = position_delta;
    program0StepperStatus.stage = PROGRAM0_STEPPER_STAGE_MOVE;
    program0StepperStatus.ack_state = 0U;
    return true;
}

void Program0StepperApp_Init(void)
{
    program0StepperStatus.stage = PROGRAM0_STEPPER_STAGE_IDLE;
    program0StepperStatus.ack_state = 0U;
    program0StepperStatus.running = 0U;
    program0StepperStatus.position_pulses = 0;
    program0StepperPendingDirection = PROGRAM0_STEPPER_DOWN_DIRECTION;
    program0StepperPendingPositionDelta = 0;
    program0StepperSettleTicks = 0U;
}

void Program0StepperApp_Start(void)
{
    /* 启动时不立即阻塞主循环，下一控制周期才发送第一条命令。 */
    program0StepperStatus.stage = PROGRAM0_STEPPER_STAGE_ENABLE;
    program0StepperStatus.ack_state = 0U;
    program0StepperStatus.running = 1U;
    program0StepperSettleTicks = 0U;
}

bool Program0StepperApp_Update(void)
{
    if (program0StepperStatus.running == 0U) {
        return false;
    }

    /* 点动等待只限制下一条位置命令，不阻塞主循环、显示和Key2紧急停止。 */
    if ((program0StepperStatus.stage == PROGRAM0_STEPPER_STAGE_ACTIVE) &&
        (program0StepperSettleTicks != 0U)) {
        program0StepperSettleTicks--;
    }

    if (program0StepperStatus.stage == PROGRAM0_STEPPER_STAGE_ENABLE) {
        if (!Program0StepperApp_SendEnable()) {
            program0StepperStatus.stage = PROGRAM0_STEPPER_STAGE_ERROR;
            program0StepperStatus.ack_state = 2U;
            program0StepperStatus.running = 0U;
            return false;
        }

        /* Key2只负责使能；等待Key1或Key4明确请求后才执行一次点动。 */
        program0StepperStatus.stage = PROGRAM0_STEPPER_STAGE_ACTIVE;
        program0StepperStatus.ack_state = 1U;
        return true;
    }

    if (program0StepperStatus.stage == PROGRAM0_STEPPER_STAGE_MOVE) {
        if (!Program0StepperApp_SendMove()) {
            program0StepperStatus.stage = PROGRAM0_STEPPER_STAGE_ERROR;
            program0StepperStatus.ack_state = 2U;
            program0StepperStatus.running = 0U;
            return false;
        }

        /* 收到成功应答后才更新有符号位置，通信失败不会产生虚假位移。 */
        program0StepperStatus.position_pulses +=
            program0StepperPendingPositionDelta;
        program0StepperSettleTicks = PROGRAM0_STEPPER_SETTLE_TICKS;

        /* 每次Key4请求只发送一条位置命令，完成后重新等待下一次按键。 */
        program0StepperStatus.stage = PROGRAM0_STEPPER_STAGE_ACTIVE;
        program0StepperStatus.ack_state = 1U;
    }

    return true;
}

bool Program0StepperApp_RequestDownStep(void)
{
    return Program0StepperApp_RequestStep(
        PROGRAM0_STEPPER_DOWN_DIRECTION,
        -(int16_t)PROGRAM0_STEPPER_STEP_PULSES);
}

bool Program0StepperApp_RequestUpStep(void)
{
    return Program0StepperApp_RequestStep(
        PROGRAM0_STEPPER_UP_DIRECTION,
        (int16_t)PROGRAM0_STEPPER_STEP_PULSES);
}

void Program0StepperApp_Stop(void)
{
    uint8_t response[2];

    if ((program0StepperStatus.stage == PROGRAM0_STEPPER_STAGE_IDLE) ||
        (program0StepperStatus.stage == PROGRAM0_STEPPER_STAGE_STOPPED)) {
        return;
    }

    /*
     * 停止时先丢弃迟到应答，再发送一次F7。F7应答只用于清空FIFO，
     * 即使未收到也保持停车状态，避免主循环反复重发停止命令。
     */
    BspEmmStepper_ClearReceive();
    if (BspEmmStepper_Stop(PROGRAM0_STEPPER_ADDRESS)) {
        (void)BspEmmStepper_Receive(response,
                                    2U,
                                    PROGRAM0_STEPPER_RX_TIMEOUT_LOOPS);
    }

    program0StepperStatus.stage = PROGRAM0_STEPPER_STAGE_STOPPED;
    program0StepperStatus.running = 0U;
    program0StepperSettleTicks = 0U;
}

void Program0StepperApp_GetStatus(Program0StepperStatus_s *status)
{
    if (status != NULL) {
        *status = program0StepperStatus;
    }
}
