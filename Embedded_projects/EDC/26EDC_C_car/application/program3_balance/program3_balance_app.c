#include "program3_balance_app.h"

#include "ball_balance_controller.h"
#include "bsp_emm_stepper.h"
#include "bsp_k230_vision.h"
#include "k230_vision_protocol.h"
#include "program3_balance_pid.h"
#include "program45_balance_pid.h"
#include "water_pipe_axis.h"

#include <stddef.h>

/**
 * @brief 三点像素标定值，分别对应-5cm、O点和+5cm实测中位数
 * @note 两侧跨度分别为122和121像素，分段换算可消除这1像素不对称。
 */
#define PROGRAM3_PIXEL_MINUS_5CM (200)
#define PROGRAM3_PIXEL_ZERO      (322)
#define PROGRAM3_PIXEL_PLUS_5CM  (443)

/** @brief 步进驱动器串口地址，必须与驱动板UartAddr菜单保持一致。 */
#define PROGRAM3_STEPPER_ADDRESS         (0xE0U)

/**
 * @brief 驱动器完成每段位置命令的速度档，协议合法范围为0..127
 * @note 调大只缩短电机执行时间，不会直接增大PD计算出的水管倾角。
 */
#define PROGRAM3_STEPPER_SPEED_LEVEL     (100U)

/**
 * @brief 每次视觉更新最多改变80脉冲，限制电机目标变化速度
 * @note 调大可更快追随，但会突然改变倾角并增加超调；调小更平滑。
 */
#define PROGRAM3_MAX_STEP_PULSES         (80)

/**
 * @brief 水管目标与已命令位置相差不超过4脉冲时不发送新命令
 * @note 用于过滤约1像素视觉噪声引起的细碎往复动作。
 */
#define PROGRAM3_STEP_DEADBAND_PULSES    (4)

/** @brief 每条位置命令间隔至少30ms，防止上一段运动未完成就连续发命令。 */
#define PROGRAM3_COMMAND_COOLDOWN_TICKS  (3U)

/** @brief 超过100ms没有新frame_id时放弃旧视觉帧，保持最近一次控制目标。 */
#define PROGRAM3_VISION_TIMEOUT_TICKS    (10U)

/** @brief 115200下等待步进应答的有限轮询次数，防止故障卡死主循环。 */
#define PROGRAM3_RX_TIMEOUT_LOOPS        (100000U)

static K230VisionParser_s program3VisionParser;
static K230VisionFrame_s program3LatestVision;
static BallBalanceController_s program3Controller;
static BallBalanceOutput_s program3ControllerOutput;
static Program3BalanceStatus_s program3Status;
static uint8_t program3HasVisionFrame;
static uint8_t program3HasProcessedFrame;
static uint8_t program3ProcessedFrameId;
static uint8_t program3MeasurementTicks;
static uint8_t program3CommandCooldownTicks;
static uint8_t program3StepperEnabled;

/** @brief 1表示程序4/5只维持O点，0表示程序3执行正负5cm正式流程。 */
static uint8_t program3ZeroHoldOnly;

/** @brief 记录一次通信异常并等待30ms；异常不再自动结束程序3。 */
static void Program3BalanceApp_RecordCommunicationError(void)
{
    if (program3Status.communication_errors < UINT8_MAX) {
        program3Status.communication_errors++;
    }
    program3CommandCooldownTicks = PROGRAM3_COMMAND_COOLDOWN_TICKS;
}

static bool Program3BalanceApp_IsCalibrationValid(void)
{
    float ignored_position;

    return BallBalanceController_PixelToMm(
        PROGRAM3_PIXEL_ZERO,
        PROGRAM3_PIXEL_MINUS_5CM,
        PROGRAM3_PIXEL_ZERO,
        PROGRAM3_PIXEL_PLUS_5CM,
        &ignored_position);
}

static bool Program3BalanceApp_ReceiveAck(void)
{
    uint8_t response[2];
    uint8_t ack_value;

    if (!BspEmmStepper_Receive(response, 2U, PROGRAM3_RX_TIMEOUT_LOOPS)) {
        return false;
    }
    return EmmStepperProtocol_ParseU8(PROGRAM3_STEPPER_ADDRESS,
                                      response,
                                      2U,
                                      &ack_value) &&
           (ack_value == 0x01U);
}

static bool Program3BalanceApp_EnableStepper(void)
{
    /*
     * 使能命令只负责把驱动器置为可运行状态，部分驱动器不会返回使能应答。
     * 不用这条可选应答阻塞控制启动；后续读取E0 36实际位置会继续验证UART2，
     * 读取失败时只累计错误并在下一周期重试，不会结束小球控制。
     */
    BspEmmStepper_ClearReceive();
    return BspEmmStepper_SetEnabled(PROGRAM3_STEPPER_ADDRESS, true);
}

/** @brief 读取E0 36实际角度，并换算为32细分下的位置脉冲。 */
static bool Program3BalanceApp_ReadHardwarePosition(int32_t *position_pulses)
{
    uint8_t response[5];
    int32_t raw_position;

    BspEmmStepper_ClearReceive();
    if (!BspEmmStepper_Request(PROGRAM3_STEPPER_ADDRESS,
                               EMM_STEPPER_READ_REAL_POSITION) ||
        !BspEmmStepper_Receive(response,
                               5U,
                               PROGRAM3_RX_TIMEOUT_LOOPS) ||
        !EmmStepperProtocol_ParseI32(PROGRAM3_STEPPER_ADDRESS,
                                     response,
                                     5U,
                                     &raw_position)) {
        return false;
    }

    /* 读取驱动器当前绝对位置；上电机械零点由硬件回零保证。 */
    *position_pulses =
        WaterPipeAxis_EncoderCountsToPulses(raw_position);
    return true;
}

static bool Program3BalanceApp_Move(int32_t signed_pulses)
{
    EmmStepper_Direction_e direction;
    uint16_t pulse_count;

    if (signed_pulses > 0) {
        /* 软件正位置与程序0的Key1上升方向保持一致。 */
        direction = EMM_STEPPER_DIRECTION_REVERSE;
        pulse_count = (uint16_t)signed_pulses;
    } else {
        direction = EMM_STEPPER_DIRECTION_FORWARD;
        pulse_count = (uint16_t)(-signed_pulses);
    }

    BspEmmStepper_ClearReceive();
    return BspEmmStepper_Move(PROGRAM3_STEPPER_ADDRESS,
                              direction,
                              PROGRAM3_STEPPER_SPEED_LEVEL,
                              pulse_count) &&
           Program3BalanceApp_ReceiveAck();
}

static void Program3BalanceApp_MoveToward(float target_angle_degrees)
{
    int32_t actual_pulses;
    int32_t target_pulses;
    int32_t delta;

    if (!Program3BalanceApp_ReadHardwarePosition(&actual_pulses)) {
        Program3BalanceApp_RecordCommunicationError();
        return;
    }

    program3Status.pipe_actual_pulses = actual_pulses;
    program3Status.pipe_actual_angle_degrees =
        WaterPipeAxis_MotorPulsesToAngleDegrees(actual_pulses);
    program3Status.pipe_commanded_pulses = actual_pulses;
    target_pulses = WaterPipeAxis_MotorAngleDegreesToPulses(
        target_angle_degrees);
    delta = target_pulses - actual_pulses;

    /* 冷却期只禁止重复发运动命令，实际角度仍在每次控制更新时刷新。 */
    if (program3CommandCooldownTicks != 0U) {
        return;
    }

    if ((delta >= -PROGRAM3_STEP_DEADBAND_PULSES) &&
        (delta <= PROGRAM3_STEP_DEADBAND_PULSES)) {
        return;
    }
    if (delta > PROGRAM3_MAX_STEP_PULSES) {
        delta = PROGRAM3_MAX_STEP_PULSES;
    } else if (delta < -PROGRAM3_MAX_STEP_PULSES) {
        delta = -PROGRAM3_MAX_STEP_PULSES;
    }

    if (!Program3BalanceApp_Move(delta)) {
        Program3BalanceApp_RecordCommunicationError();
        return;
    }

    program3Status.communication_errors = 0U;
    program3Status.pipe_commanded_pulses = actual_pulses + delta;
    program3CommandCooldownTicks = PROGRAM3_COMMAND_COOLDOWN_TICKS;
}

void Program3BalanceApp_Init(void)
{
    K230VisionProtocol_Init(&program3VisionParser);
    BallBalanceController_Init(&program3Controller,
                               Program3BalancePid_GetConfig());
    program3LatestVision.ball_pixel = 0;
    program3LatestVision.valid = 0U;
    program3LatestVision.frame_id = 0U;
    program3ControllerOutput.target_position_mm = 0.0f;
    program3ControllerOutput.current_position_mm = 0.0f;
    program3ControllerOutput.error_mm = 0.0f;
    program3ControllerOutput.velocity_mm_per_second = 0.0f;
    program3ControllerOutput.pipe_target_angle_degrees = 0.0f;
    program3ControllerOutput.stage = BALL_BALANCE_STAGE_IDLE;
    program3ControllerOutput.finished = 0U;
    program3HasVisionFrame = 0U;
    program3HasProcessedFrame = 0U;
    program3ProcessedFrameId = 0U;
    program3MeasurementTicks = 0U;
    program3CommandCooldownTicks = 0U;
    program3StepperEnabled = 0U;
    program3ZeroHoldOnly = 0U;

    program3Status.received_pixel = 0;
    program3Status.received_valid = 0U;
    program3Status.received_frame_id = 0U;
    program3Status.target_position_mm = 0.0f;
    program3Status.current_position_mm = 0.0f;
    program3Status.error_mm = 0.0f;
    program3Status.ball_velocity_mm_per_second = 0.0f;
    program3Status.pipe_target_angle_degrees = 0.0f;
    program3Status.pipe_commanded_pulses = 0;
    program3Status.pipe_actual_pulses = 0;
    program3Status.pipe_actual_angle_degrees = 0.0f;
    program3Status.pipe_actual_angle_degrees = 0.0f;
    program3Status.stage = BALL_BALANCE_STAGE_IDLE;
    program3Status.vision_valid = 0U;
    program3Status.calibration_valid =
        Program3BalanceApp_IsCalibrationValid() ? 1U : 0U;
    program3Status.running = 0U;
    program3Status.finished = 0U;
    program3Status.communication_errors = 0U;
    program3Status.vision_age_ticks = UINT8_MAX;
    program3Status.control_ready = 0U;
}

void Program3BalanceApp_ServiceVision(void)
{
    uint8_t byte;
    K230VisionFrame_s frame;

    if (program3Status.vision_age_ticks < UINT8_MAX) {
        program3Status.vision_age_ticks++;
    }

    while (BspK230Vision_ReadByte(&byte)) {
        if (K230VisionProtocol_PushByte(&program3VisionParser, byte, &frame)) {
            /* 只有frame_id变化才代表摄像头产生了新的位置测量。 */
            if ((program3HasVisionFrame == 0U) ||
                (frame.frame_id != program3LatestVision.frame_id)) {
                program3Status.vision_age_ticks = 0U;
            }
            program3LatestVision = frame;
            program3HasVisionFrame = 1U;
            /* 保存协议原始字段，VOFA可在不启动程序3时直接检查K230通信。 */
            program3Status.received_pixel = frame.ball_pixel;
            program3Status.received_valid = frame.valid;
            program3Status.received_frame_id = frame.frame_id;
        }
    }

    program3Status.vision_valid =
        ((program3HasVisionFrame != 0U) &&
         (program3LatestVision.valid != 0U) &&
         (program3Status.vision_age_ticks <=
          PROGRAM3_VISION_TIMEOUT_TICKS))
            ? 1U
            : 0U;
}

/** @brief 按指定模式复位公共状态，并直接进入控制。 */
static void Program3BalanceApp_StartInternal(uint8_t zero_hold_only)
{
    /* 每次启动按题目载入独立参数，防止程序3与程序4/5互相影响。 */
    BallBalanceController_Init(
        &program3Controller,
        (zero_hold_only != 0U)
            ? Program45BalancePid_GetConfig()
            : Program3BalancePid_GetConfig());

    program3Status.calibration_valid =
        Program3BalanceApp_IsCalibrationValid() ? 1U : 0U;
    program3Status.communication_errors = 0U;
    program3Status.finished = 0U;
    program3Status.pipe_target_angle_degrees = 0.0f;
    program3Status.pipe_actual_pulses = 0;
    program3Status.control_ready = 0U;
    program3HasProcessedFrame = 0U;
    program3MeasurementTicks = 0U;
    program3CommandCooldownTicks = 0U;
    program3ZeroHoldOnly = zero_hold_only;

    if (program3Status.calibration_valid == 0U) {
        program3Status.stage = BALL_BALANCE_STAGE_IDLE;
        program3Status.running = 0U;
        return;
    }

    program3Status.target_position_mm = 0.0f;
    program3Status.control_ready = 1U;
    if (zero_hold_only != 0U) {
        BallBalanceController_StartZeroHold(&program3Controller);
        program3Status.stage = BALL_BALANCE_STAGE_HOLD_ZERO;
    } else {
        BallBalanceController_Start(&program3Controller);
        program3Status.stage = BALL_BALANCE_STAGE_MOVE_POSITIVE;
    }
    program3Status.running = 1U;
    program3StepperEnabled = 0U;
}

void Program3BalanceApp_Start(void)
{
    /* 程序3使用完整的正负5cm目标序列。 */
    Program3BalanceApp_StartInternal(0U);
}

void Program3BalanceApp_StartZeroHold(void)
{
    /* 程序4/5复用相同PID，但目标始终保持为O点。 */
    Program3BalanceApp_StartInternal(1U);
}

bool Program3BalanceApp_Update(void)
{
    bool new_frame;
    float position_mm;
    float sample_period_seconds;

    if (program3Status.running == 0U) {
        return false;
    }

    if (program3CommandCooldownTicks != 0U) {
        program3CommandCooldownTicks--;
    }
    if (program3MeasurementTicks < UINT8_MAX) {
        program3MeasurementTicks++;
    }

    if (program3StepperEnabled == 0U) {
        if (program3CommandCooldownTicks != 0U) {
            return true;
        }
        if (!Program3BalanceApp_EnableStepper()) {
            Program3BalanceApp_RecordCommunicationError();
            return true;
        }
        program3Status.communication_errors = 0U;
        program3StepperEnabled = 1U;
    }

    new_frame = (program3HasVisionFrame != 0U) &&
                ((program3HasProcessedFrame == 0U) ||
                 (program3LatestVision.frame_id != program3ProcessedFrameId));

    if (new_frame) {
        program3HasProcessedFrame = 1U;
        program3ProcessedFrameId = program3LatestVision.frame_id;
        if ((program3LatestVision.valid != 0U) &&
            BallBalanceController_PixelToMm(
                program3LatestVision.ball_pixel,
                PROGRAM3_PIXEL_MINUS_5CM,
                PROGRAM3_PIXEL_ZERO,
                PROGRAM3_PIXEL_PLUS_5CM,
                &position_mm)) {
            sample_period_seconds =
                0.01f * (float)program3MeasurementTicks;
            program3MeasurementTicks = 0U;
            BallBalanceController_Update(&program3Controller,
                                         position_mm,
                                         sample_period_seconds,
                                         &program3ControllerOutput);
            program3Status.target_position_mm =
                program3ControllerOutput.target_position_mm;
            program3Status.current_position_mm =
                program3ControllerOutput.current_position_mm;
            program3Status.error_mm = program3ControllerOutput.error_mm;
            program3Status.ball_velocity_mm_per_second =
                program3ControllerOutput.velocity_mm_per_second;
            program3Status.pipe_target_angle_degrees =
                program3ControllerOutput.pipe_target_angle_degrees;
            program3Status.stage =
                (uint8_t)program3ControllerOutput.stage;
            program3Status.finished = program3ControllerOutput.finished;
        }
    }

    /* 视觉暂时无新帧时保持最近一次目标，下一帧有效数据到来后继续控制。 */
    Program3BalanceApp_MoveToward(
        program3Status.pipe_target_angle_degrees);
    return true;
}

void Program3BalanceApp_Stop(void)
{
    uint8_t response[2];

    if ((program3Status.running == 0U) &&
        (program3StepperEnabled == 0U)) {
        return;
    }

    BspEmmStepper_ClearReceive();
    if (BspEmmStepper_Stop(PROGRAM3_STEPPER_ADDRESS)) {
        (void)BspEmmStepper_Receive(response,
                                    2U,
                                    PROGRAM3_RX_TIMEOUT_LOOPS);
    }
    program3Status.running = 0U;
    program3StepperEnabled = 0U;
    program3Status.control_ready = 0U;
    program3CommandCooldownTicks = 0U;
}

void Program3BalanceApp_GetStatus(Program3BalanceStatus_s *status)
{
    if (status != NULL) {
        *status = program3Status;
    }
}
