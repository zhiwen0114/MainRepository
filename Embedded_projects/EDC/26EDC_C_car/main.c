/*
 * Copyright (c) 2021, Texas Instruments Incorporated
 * All rights reserved.
 */

#include "ti_msp_dl_config.h"

#include "OLED.h"
#include "Trace.h"
#include "VOFA.h"
#include "bsp_encoder.h"
#include "bsp_k230_vision.h"
#include "line_follow_app.h"
#include "program0_stepper_app.h"
#include "program3_balance_app.h"
#include "program_selector.h"
#include "program4_chassis_app.h"

#include <stdbool.h>
#include <stdint.h>

/** @brief 1 MHz定时器实现10 ms控制周期所需的装载值 */
#define CONTROL_TIMER_LOAD_VALUE (9999U)

/** @brief 每10个控制周期发送一次遥测，对应100 ms */
#define TELEMETRY_CONTROL_TICKS  (10U)

/** @brief Key3按下或释放必须连续稳定3个周期，对应30 ms */
#define KEY3_STABLE_TICKS        (3U)

/** @brief Key2按下或释放必须连续稳定3个周期，对应30 ms */
#define KEY2_STABLE_TICKS        (3U)

/** @brief Key4按下或释放必须连续稳定3个周期，对应30 ms */
#define KEY4_STABLE_TICKS        (3U)

/** @brief Key1按下或释放必须连续稳定3个周期，对应30 ms */
#define KEY1_STABLE_TICKS        (3U)

/** @brief 程序0用于UART2步进电机低速小脉冲台架测试 */
#define PROGRAM_STEPPER_DEBUG    (0U)

/** @brief 程序2执行当前已经完成的循迹一圈停车 */
#define PROGRAM_LINE_FOLLOW_LAP  (2U)

/** @brief 程序3执行静止底盘下O点到正负5cm的滚球控制。 */
#define PROGRAM_BALL_BALANCE_STATIC (3U)

/** @brief 程序4执行小球平衡下的一圈加追加路段循迹。 */
#define PROGRAM_BALANCE_CHASSIS  (4U)

/** @brief 程序5与程序4共用底盘流程，后续只需叠加各自的小球目标逻辑。 */
#define PROGRAM_BALANCE_FULL_COURSE (5U)

/**
 * @brief 当前场地一圈的两轮绝对编码器计数和
 * @note 更换场地后只修改此项，其他终点减速参数保持实车标定值不变。
 */
#define LINE_FOLLOW_TOTAL_COUNT (20812U)

/** @brief 已标定的终点减速距离，两轮绝对编码器计数和为550 */
#define LINE_FOLLOW_BRAKE_DISTANCE_COUNT (550U)

/** @brief 减速起点由总距离自动前移固定制动距离，当前结果为14700 */
#define LINE_FOLLOW_APPROACH_COUNT \
    (LINE_FOLLOW_TOTAL_COUNT - LINE_FOLLOW_BRAKE_DISTANCE_COUNT)

/** @brief 进入减速区时的基础PWM上限，与正常直线速度一致 */
#define LINE_FOLLOW_APPROACH_START_PWM (42.0f)

/** @brief 已标定的终点最低基础PWM，保持20可复现当前制动效果 */
#define LINE_FOLLOW_APPROACH_MIN_PWM   (20.0f)

/** @brief 已标定的终点基础PWM变化量，每10 ms最大为3 */
#define LINE_FOLLOW_APPROACH_SLEW_STEP (3.0f)

/** @brief 终点转向PWM最多为当前基础PWM的一半，避免单侧电机突然冲高 */
#define LINE_FOLLOW_APPROACH_TURN_RATIO (0.5f)

/** @brief 终点阶段每10 ms转向PWM最大变化量，小于正常阶段的10 */
#define LINE_FOLLOW_APPROACH_TURN_SLEW_STEP (2.0f)

/** @brief 七项应用程序选择器，默认选择程序2 */
static ProgramSelector programSelector;

/** @brief OLED上一次显示的程序0阶段，UINT8_MAX表示需要强制刷新。 */
static uint8_t displayedProgram0Stage = UINT8_MAX;

/** @brief OLED上一次显示的程序0应答状态，UINT8_MAX表示需要强制刷新。 */
static uint8_t displayedProgram0Ack = UINT8_MAX;

/** @brief OLED上一次显示的程序0有符号位置，INT32_MAX表示需要强制刷新。 */
static int32_t displayedProgram0PositionPulses = INT32_MAX;

/** @brief 当前运行程序的左轮累计编码器计数，按Key2启动时清零 */
static int32_t leftEncoderTotal = 0;

/** @brief 当前运行程序的右轮累计编码器计数，按Key2启动时清零 */
static int32_t rightEncoderTotal = 0;

/** @brief 调试期变量，保存待发送的18路VOFA数据 */
static float vofaBuffer[18];

/** @brief 调试期变量，1表示运行，-1表示停车等待按键 */
volatile int8_t Run_Flag = -1;

/** @brief 定时中断与主循环共享的控制节拍标志 */
static volatile uint8_t controlTickPending = 0U;

/** @brief 按键启动后等待主循环初始化当前程序的请求标志 */
static volatile uint8_t programStartPending = 0U;

/** @brief Key3稳定按下后由轮询逻辑置位的程序切换请求 */
static volatile uint8_t programNextPending = 0U;

/** @brief Key2稳定按下后由轮询逻辑置位的运行切换请求 */
static volatile uint8_t runTogglePending = 0U;

/** @brief 运行时间10 ms节拍累计值，停车时保持，每次启动时清零 */
static volatile uint32_t runTimeTicks = 0U;

/** @brief 程序3到达-5cm稳定状态后置1，只冻结显示计时而不停止保持控制。 */
static volatile uint8_t runTimerFrozen = 0U;

/** @brief Key3当前连续检测到低电平的周期数 */
static uint8_t key3PressedTicks = 0U;

/** @brief Key3当前连续检测到高电平的周期数 */
static uint8_t key3ReleasedTicks = 0U;

/** @brief Key3是否已经稳定释放，按住期间只允许切换一次程序 */
static bool key3Armed = false;

/** @brief Key2当前连续检测到低电平的周期数 */
static uint8_t key2PressedTicks = 0U;

/** @brief Key2当前连续检测到高电平的周期数 */
static uint8_t key2ReleasedTicks = 0U;

/** @brief Key2是否已经稳定释放，上电后也必须先确认释放才允许按下事件 */
static bool key2Armed = false;

/** @brief Key4当前连续检测到低电平的周期数 */
static uint8_t key4PressedTicks = 0U;

/** @brief Key4当前连续检测到高电平的周期数 */
static uint8_t key4ReleasedTicks = 0U;

/** @brief Key4是否已经稳定释放，按住期间只允许触发一次向下运动 */
static bool key4Armed = false;

/** @brief Key1当前连续检测到低电平的周期数 */
static uint8_t key1PressedTicks = 0U;

/** @brief Key1当前连续检测到高电平的周期数 */
static uint8_t key1ReleasedTicks = 0U;

/** @brief Key1是否已经稳定释放，按住期间只允许触发一次向上运动 */
static bool key1Armed = false;

/**
 * @brief 原子地取走一个控制节拍
 * @retval true 定时中断已产生新节拍
 * @retval false 当前没有新节拍
 * @note   标志只保留最新节拍；若某次循环超时，不连续补算过期控制。
 */
static bool Main_TakeControlTick(void)
{
    bool tickReady;
    uint32_t interruptState = __get_PRIMASK();

    __disable_irq();
    tickReady = (controlTickPending != 0U);
    controlTickPending = 0U;
    if (interruptState == 0U) {
        __enable_irq();
    }

    return tickReady;
}

/**
 * @brief 初始化OLED运行时间显示区域
 * @note   固定格式为00.0s，小数点和单位只在上电时绘制一次。
 */
static void Main_InitRunTimeDisplay(void)
{
    OLED_ShowString(1, 1, "00.0s");
}

/**
 * @brief 取得编码器累计值的绝对值
 * @param value 有符号累计计数
 * @return 不受电机安装方向影响的正计数
 */
static uint32_t Main_AbsEncoderCount(int32_t value)
{
    return (value < 0)
               ? (uint32_t)(-(int64_t)value)
               : (uint32_t)value;
}

/**
 * @brief 按终点减速区内的编码器进度计算基础PWM上限
 * @param encoderCount 两轮绝对累计计数之和
 * @return 从42线性降低到20的基础PWM上限
 * @note 减速起点以前保持正常速度；总距离以后保持最低速度，不继续降到0。
 */
static float Main_CalculateApproachPwm(uint32_t encoderCount)
{
    float progress;

    if (encoderCount <= LINE_FOLLOW_APPROACH_COUNT) {
        return LINE_FOLLOW_APPROACH_START_PWM;
    }
    if (encoderCount >= LINE_FOLLOW_TOTAL_COUNT) {
        return LINE_FOLLOW_APPROACH_MIN_PWM;
    }

    progress = (float)(encoderCount - LINE_FOLLOW_APPROACH_COUNT) /
               (float)LINE_FOLLOW_BRAKE_DISTANCE_COUNT;
    return LINE_FOLLOW_APPROACH_START_PWM -
           progress * (LINE_FOLLOW_APPROACH_START_PWM -
                       LINE_FOLLOW_APPROACH_MIN_PWM);
}

/**
 * @brief 在OLED第二行显示实际运行标志
 * @note 直接显示Run_Flag的+1/-1，便于判断是否发生了意外状态切换。
 */
static void Main_UpdateRunFlagDisplay(void)
{
    if (ProgramSelector_Get(&programSelector) == PROGRAM_STEPPER_DEBUG) {
        /* 程序0第三行使用紧凑布局，R:+1/-1中的R表示运行状态。 */
        OLED_ShowChar(3, 12, (Run_Flag == 1) ? '+' : '-');
        return;
    }

    OLED_ShowString(
        2,
        1,
        (Run_Flag == 1) ? "RUN:+1          " : "RUN:-1          ");
}

/**
 * @brief 只在状态变化时更新程序0的阶段、应答和有符号位置
 */
static void Main_UpdateProgram0StepperDisplay(void)
{
    Program0StepperStatus_s status;
    char ack_character;

    Program0StepperApp_GetStatus(&status);
    ack_character = (status.ack_state == 1U) ? '1' :
                    ((status.ack_state == 2U) ? '0' : '-');

    if (displayedProgram0Stage != (uint8_t)status.stage) {
        displayedProgram0Stage = (uint8_t)status.stage;
        OLED_ShowChar(3, 8, (char)('0' + displayedProgram0Stage));
    }
    if (displayedProgram0Ack != status.ack_state) {
        displayedProgram0Ack = status.ack_state;
        OLED_ShowChar(4, 3, ack_character);
    }
    if (displayedProgram0PositionPulses != status.position_pulses) {
        displayedProgram0PositionPulses = status.position_pulses;
        /* 显示平衡点两侧的有符号脉冲位置，正为上升、负为下降。 */
        OLED_ShowSignedNum(4, 7, displayedProgram0PositionPulses, 4U);
    }
}

/** @brief 更新程序3的阶段、视觉状态、标定状态、球位置和误差。 */
static void Main_UpdateProgram3BalanceDisplay(void)
{
    Program3BalanceStatus_s status;

    Program3BalanceApp_GetStatus(&status);
    OLED_ShowChar(3, 6, (char)('0' + status.stage));
    OLED_ShowChar(3, 10, (status.vision_valid != 0U) ? '1' : '0');
    OLED_ShowChar(3, 14, (status.calibration_valid != 0U) ? '1' : '0');
    OLED_ShowSignedNum(4, 3, (int32_t)status.current_position_mm, 3U);
    OLED_ShowSignedNum(4, 10, (int32_t)status.error_mm, 3U);
}

/**
 * @brief 更新第三行程序编号，并为程序0准备步进电机测试界面
 * @param program 当前程序编号，范围0..6
 */
static void Main_UpdateProgramDisplay(uint8_t program)
{
    if (program == PROGRAM_STEPPER_DEBUG) {
        OLED_ShowString(2, 1, "STEP:E0 115200  ");
        OLED_ShowString(3, 1, "P:0 ST:0 R:-1   ");
        OLED_ShowString(4, 1, "A:- P:+0000    ");
        displayedProgram0Stage = UINT8_MAX;
        displayedProgram0Ack = UINT8_MAX;
        displayedProgram0PositionPulses = INT32_MAX;
        Main_UpdateProgram0StepperDisplay();
    } else if (program == PROGRAM_BALL_BALANCE_STATIC) {
        OLED_ShowString(3, 1, "P3 S:0 V:0 C:0  ");
        OLED_ShowString(4, 1, "X:+000 E:+000   ");
        Main_UpdateProgram3BalanceDisplay();
    } else {
        OLED_ShowString(3, 1, "PROGRAM: 0      ");
        OLED_ShowString(4, 1, "                ");
        OLED_ShowChar(3, 10, (char)('0' + program));
    }
    Main_UpdateRunFlagDisplay();
}

/**
 * @brief 刷新OLED上的运行时间数字
 * @param deciseconds 本次运行时间，单位0.1 s
 * @param displayedTens 已显示的秒十位，由调用者持有，不允许为空
 * @note   每0.1 s只更新秒个位和小数位；秒十位只在每10 s变化时更新。
 */
static void Main_UpdateRunTimeDisplay(
    uint32_t deciseconds,
    uint8_t *displayedTens)
{
    uint32_t seconds = (deciseconds / 10U) % 100U;
    uint8_t tens = (uint8_t)(seconds / 10U);

    if (tens != *displayedTens) {
        *displayedTens = tens;
        OLED_ShowChar(1, 1, (char)('0' + tens));
    }
    OLED_ShowChar(1, 2, (char)('0' + (seconds % 10U)));
    OLED_ShowChar(1, 4, (char)('0' + (deciseconds % 10U)));
}

/**
 * @brief 每10 ms轮询并消抖Key3程序选择按键
 * @note 连续30 ms低电平才产生一次切换请求；按住期间不重复触发，只有连续
 *       30 ms高电平确认释放后才重新布防，从根本上过滤短促电气毛刺。
 */
static void Main_PollProgramKey(void)
{
    bool pressed =
        (DL_GPIO_readPins(INT_PUT_Key3_PORT, INT_PUT_Key3_PIN) == 0U);

    if (pressed) {
        key3ReleasedTicks = 0U;
        if (key3Armed) {
            if (key3PressedTicks < KEY3_STABLE_TICKS) {
                key3PressedTicks++;
            }
            if (key3PressedTicks >= KEY3_STABLE_TICKS) {
                key3PressedTicks = 0U;
                key3Armed = false;
                programNextPending = 1U;
            }
        }
        return;
    }

    key3PressedTicks = 0U;
    if (!key3Armed) {
        if (key3ReleasedTicks < KEY3_STABLE_TICKS) {
            key3ReleasedTicks++;
        }
        if (key3ReleasedTicks >= KEY3_STABLE_TICKS) {
            key3ReleasedTicks = 0U;
            key3Armed = true;
        }
    }
}

/**
 * @brief 每10 ms轮询并消抖Key2运行按键
 * @note 连续30 ms低电平才产生一次切换请求；按住期间不重复触发，只有连续
 *       30 ms高电平确认释放后才重新布防，从根本上过滤短促电气毛刺。
 */
static void Main_PollRunKey(void)
{
    bool pressed =
        (DL_GPIO_readPins(INT_PUT_Key2_PORT, INT_PUT_Key2_PIN) == 0U);

    if (pressed) {
        key2ReleasedTicks = 0U;
        if (key2Armed) {
            if (key2PressedTicks < KEY2_STABLE_TICKS) {
                key2PressedTicks++;
            }
            if (key2PressedTicks >= KEY2_STABLE_TICKS) {
                key2PressedTicks = 0U;
                key2Armed = false;
                runTogglePending = 1U;
            }
        }
        return;
    }

    key2PressedTicks = 0U;
    if (!key2Armed) {
        if (key2ReleasedTicks < KEY2_STABLE_TICKS) {
            key2ReleasedTicks++;
        }
        if (key2ReleasedTicks >= KEY2_STABLE_TICKS) {
            key2ReleasedTicks = 0U;
            key2Armed = true;
        }
    }
}

/**
 * @brief 每10 ms轮询并消抖程序0的Key4向下点动按键
 * @note 连续30 ms低电平才请求一次100脉冲运动；必须稳定释放后才能再次触发。
 *       仅程序0已经由Key2启动并完成使能时接受请求，其他程序完全忽略。
 */
static void Main_PollStepperDownKey(void)
{
    bool pressed =
        (DL_GPIO_readPins(INT_PUT_Key4_PORT, INT_PUT_Key4_PIN) == 0U);

    if (pressed) {
        key4ReleasedTicks = 0U;
        if (key4Armed) {
            if (key4PressedTicks < KEY4_STABLE_TICKS) {
                key4PressedTicks++;
            }
            if (key4PressedTicks >= KEY4_STABLE_TICKS) {
                key4PressedTicks = 0U;
                key4Armed = false;
                if (ProgramSelector_Get(&programSelector) ==
                    PROGRAM_STEPPER_DEBUG) {
                    (void)Program0StepperApp_RequestDownStep();
                }
            }
        }
        return;
    }

    key4PressedTicks = 0U;
    if (!key4Armed) {
        if (key4ReleasedTicks < KEY4_STABLE_TICKS) {
            key4ReleasedTicks++;
        }
        if (key4ReleasedTicks >= KEY4_STABLE_TICKS) {
            key4ReleasedTicks = 0U;
            key4Armed = true;
        }
    }
}

/**
 * @brief 每10 ms轮询并消抖程序0的Key1向上点动按键
 * @note Key1每次请求+100脉冲，到达+700软件上限或运动等待期时请求被忽略。
 */
static void Main_PollStepperUpKey(void)
{
    bool pressed =
        (DL_GPIO_readPins(INT_PUT_Key1_PORT, INT_PUT_Key1_PIN) == 0U);

    if (pressed) {
        key1ReleasedTicks = 0U;
        if (key1Armed) {
            if (key1PressedTicks < KEY1_STABLE_TICKS) {
                key1PressedTicks++;
            }
            if (key1PressedTicks >= KEY1_STABLE_TICKS) {
                key1PressedTicks = 0U;
                key1Armed = false;
                if (ProgramSelector_Get(&programSelector) ==
                    PROGRAM_STEPPER_DEBUG) {
                    (void)Program0StepperApp_RequestUpStep();
                }
            }
        }
        return;
    }

    key1PressedTicks = 0U;
    if (!key1Armed) {
        if (key1ReleasedTicks < KEY1_STABLE_TICKS) {
            key1ReleasedTicks++;
        }
        if (key1ReleasedTicks >= KEY1_STABLE_TICKS) {
            key1ReleasedTicks = 0U;
            key1Armed = true;
        }
    }
}

/**
 * @brief 切换小车运行状态
 * @param program 当前程序编号
 * @note   本函数在主循环处理按键请求；从停车切换到运行时重新计时。
 */
static void Main_ToggleRunState(uint8_t program)
{
    /* 尚未实现的程序不响应Key2，避免误启动车辆。 */
    if ((program != PROGRAM_STEPPER_DEBUG) &&
        (program != PROGRAM_LINE_FOLLOW_LAP) &&
        (program != PROGRAM_BALL_BALANCE_STATIC) &&
        (program != PROGRAM_BALANCE_CHASSIS) &&
        (program != PROGRAM_BALANCE_FULL_COURSE)) {
        return;
    }

    Run_Flag *= -1;
    if (Run_Flag == 1) {
        runTimeTicks = 0U;
        runTimerFrozen = 0U;
        programStartPending = 1U;
        if (program == PROGRAM_LINE_FOLLOW_LAP) {
            leftEncoderTotal = 0;
            rightEncoderTotal = 0;
        }
    }
    Main_UpdateRunFlagDisplay();
}

/**
 * @brief 在主循环中处理经过稳定按下和释放消抖的Key3、Key2请求
 * @note Key3仅允许在停车时切换；Key2负责启动或停止已实现程序。
 */
static void Main_ProcessKeyRequests(void)
{
    if (programNextPending != 0U) {
        programNextPending = 0U;
        if (ProgramSelector_Next(&programSelector, Run_Flag != 1)) {
            Main_UpdateProgramDisplay(ProgramSelector_Get(&programSelector));
        }
    }

    if (runTogglePending != 0U) {
        runTogglePending = 0U;
        Main_ToggleRunState(ProgramSelector_Get(&programSelector));
    }
}

/**
 * @brief 采集并发送一帧调试遥测
 * @note   调试期接口，以100 ms周期调用，避免串口打印拖慢每次控制。
 *         前6路保留K230原始通信数据，后12路观察小球PID、步进目标和执行器反馈。
 */
static void Main_SendTelemetry(void)
{
    Program3BalanceStatus_s program3Status = {0};

    Program3BalanceApp_GetStatus(&program3Status);
    vofaBuffer[0] = (float)program3Status.received_pixel;
    vofaBuffer[1] = (float)program3Status.received_valid;
    vofaBuffer[2] = (float)program3Status.received_frame_id;
    vofaBuffer[3] = (float)program3Status.vision_age_ticks;
    vofaBuffer[4] = (float)program3Status.vision_valid;
    vofaBuffer[5] = (float)BspK230Vision_GetOverflowCount();

    /* 后12路用于观察小球PID、步进目标和执行器实际反馈。 */
    vofaBuffer[6] = program3Status.target_position_mm;
    vofaBuffer[7] = program3Status.current_position_mm;
    vofaBuffer[8] = program3Status.error_mm;
    vofaBuffer[9] = program3Status.ball_velocity_mm_per_second;
    vofaBuffer[10] = program3Status.pipe_target_angle_degrees;
    vofaBuffer[11] = program3Status.pipe_actual_angle_degrees;
    vofaBuffer[12] = (float)program3Status.pipe_actual_pulses;
    vofaBuffer[13] = (float)program3Status.pipe_commanded_pulses;
    vofaBuffer[14] = (float)program3Status.stage;
    vofaBuffer[15] = (float)program3Status.communication_errors;
    vofaBuffer[16] = (float)program3Status.control_ready;
    vofaBuffer[17] = (float)program3Status.running;
    VOFA_print(vofaBuffer, 18U);
}

int main(void)
{
    uint32_t displayedDeciseconds = UINT32_MAX;
    uint8_t displayedTimeTens = 0U;
    uint8_t telemetryTick = 0U;

    SYSCFG_DL_init();

    OLED_Init();
    OLED_Clear();
    Main_InitRunTimeDisplay();
    ProgramSelector_Init(&programSelector, PROGRAM_LINE_FOLLOW_LAP);
    Main_UpdateProgramDisplay(ProgramSelector_Get(&programSelector));

    /* GPIOA中断只保留两轮编码器；Key3改为主循环稳定电平轮询。 */
    BSP_Encoder_Reset();
    DL_GPIO_disableInterrupt(INT_PUT_Key3_PORT, INT_PUT_Key3_PIN);
    DL_GPIO_clearInterruptStatus(INT_PUT_Key3_PORT, INT_PUT_Key3_PIN);
    DL_GPIO_initDigitalInputFeatures(
        INT_PUT_Key3_IOMUX,
        DL_GPIO_INVERSION_DISABLE,
        DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_ENABLE,
        DL_GPIO_WAKEUP_DISABLE);

    /*
     * GPIOB按键全部关闭中断以隔离毛刺。Key1、Key2和Key4都改为带迟滞
     * 的上拉输入，由10 ms主循环执行稳定电平消抖；PB21继续禁用。
     */
    DL_GPIO_disableInterrupt(INT_PUT_Key4_PORT, INT_PUT_Key4_PIN);
    DL_GPIO_disableInterrupt(INT_PUT_PB21_PORT, INT_PUT_PB21_PIN);
    DL_GPIO_disableInterrupt(INT_PUT_Key2_PORT, INT_PUT_Key2_PIN);
    DL_GPIO_disableInterrupt(INT_PUT_Key1_PORT, INT_PUT_Key1_PIN);
    DL_GPIO_clearInterruptStatus(INT_PUT_Key4_PORT, INT_PUT_Key4_PIN);
    DL_GPIO_clearInterruptStatus(INT_PUT_PB21_PORT, INT_PUT_PB21_PIN);
    DL_GPIO_clearInterruptStatus(INT_PUT_Key2_PORT, INT_PUT_Key2_PIN);
    DL_GPIO_clearInterruptStatus(INT_PUT_Key1_PORT, INT_PUT_Key1_PIN);
    DL_GPIO_initDigitalInputFeatures(
        INT_PUT_Key2_IOMUX,
        DL_GPIO_INVERSION_DISABLE,
        DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_ENABLE,
        DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(
        INT_PUT_Key4_IOMUX,
        DL_GPIO_INVERSION_DISABLE,
        DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_ENABLE,
        DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_initDigitalInputFeatures(
        INT_PUT_Key1_IOMUX,
        DL_GPIO_INVERSION_DISABLE,
        DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_ENABLE,
        DL_GPIO_WAKEUP_DISABLE);
    NVIC_EnableIRQ(GPIOA_INT_IRQn);

    (void)LineFollowApp_Init();
    LineFollowApp_Stop();
    Program0StepperApp_Init();
    BspK230Vision_Init();
    Program3BalanceApp_Init();
    Program4ChassisApp_Init();

    /*
     * SysConfig将TIMA0配置为1 MHz、30 ms且默认停止。运行时只修改装载值，
     * 不改动自动生成文件，使循迹控制以10 ms固定节拍运行。
     */
    DL_TimerA_setLoadValue(TIMER_0_INST, CONTROL_TIMER_LOAD_VALUE);
    DL_TimerA_setTimerCount(TIMER_0_INST, 0U);
    NVIC_EnableIRQ(TIMER_0_INST_INT_IRQN);
    DL_TimerA_startCounter(TIMER_0_INST);
    DL_TimerA_startCounter(PWM_0_INST);

    while (1) {
        int32_t leftEncoderDelta;
        int32_t rightEncoderDelta;
        uint32_t runDeciseconds;
        uint32_t lapEncoderCount;
        uint8_t selectedProgram;
        bool telemetryDue;

        if (!Main_TakeControlTick()) {
            continue;
        }

        /* UART3持续收取K230数据，切到程序3时可立即判断视觉是否新鲜。 */
        Program3BalanceApp_ServiceVision();

        /* 所有功能按键都用稳定按下和稳定释放消抖，按住只触发一次。 */
        Main_PollProgramKey();
        Main_PollRunKey();
        Main_PollStepperDownKey();
        Main_PollStepperUpKey();
        Main_ProcessKeyRequests();
        selectedProgram = ProgramSelector_Get(&programSelector);

        /* OLED正常时调用开销极小，通信失败后负责延时重建I2C和显示控制器。 */
        OLED_Service();

        /* 每10 ms原子截取增量；程序2使用累计值规划终点前减速。 */
        (void)BSP_Encoder_GetAndClear(
            &leftEncoderDelta,
            &rightEncoderDelta);
        if ((selectedProgram == PROGRAM_LINE_FOLLOW_LAP) &&
            (Run_Flag == 1)) {
            leftEncoderTotal += leftEncoderDelta;
            rightEncoderTotal += rightEncoderDelta;
        }

        if (Run_Flag == 1) {
            if (programStartPending != 0U) {
                programStartPending = 0U;
                if (selectedProgram == PROGRAM_STEPPER_DEBUG) {
                    Program0StepperApp_Start();
                    Main_UpdateProgram0StepperDisplay();
                } else if (selectedProgram == PROGRAM_BALL_BALANCE_STATIC) {
                    Program3BalanceApp_Start();
                    Main_UpdateProgram3BalanceDisplay();
                } else if ((selectedProgram == PROGRAM_BALANCE_CHASSIS) ||
                           (selectedProgram == PROGRAM_BALANCE_FULL_COURSE)) {
                    /* 程序4/5同时启动底盘和第三题复用的小球零点保持控制。 */
                    Program3BalanceApp_StartZeroHold();
                    Program4ChassisApp_Start();
                } else {
                    LineFollowApp_Start();
                }
            }

            if (selectedProgram == PROGRAM_STEPPER_DEBUG) {
                /* 程序0只测试步进电机，明确保持底盘循迹应用停止。 */
                LineFollowApp_Stop();
                if (Program0StepperApp_Update()) {
                    DL_GPIO_setPins(OUT_PUT_LED_PORT, OUT_PUT_LED_PIN);
                } else {
                    DL_GPIO_clearPins(OUT_PUT_LED_PORT, OUT_PUT_LED_PIN);
                    Run_Flag = -1;
                    Main_UpdateRunFlagDisplay();
                }
                Main_UpdateProgram0StepperDisplay();
            } else if (selectedProgram == PROGRAM_BALL_BALANCE_STATIC) {
                Program3BalanceStatus_s program3Status;

                /* 第三题只控制摆杆，底盘电机在整个过程中保持停止。 */
                LineFollowApp_Stop();
                if (Program3BalanceApp_Update()) {
                    DL_GPIO_setPins(OUT_PUT_LED_PORT, OUT_PUT_LED_PIN);
                    Program3BalanceApp_GetStatus(&program3Status);
                    if (program3Status.finished != 0U) {
                        runTimerFrozen = 1U;
                    }
                } else {
                    DL_GPIO_clearPins(OUT_PUT_LED_PORT, OUT_PUT_LED_PIN);
                    Run_Flag = -1;
                    Main_UpdateRunFlagDisplay();
                }
            } else if ((selectedProgram == PROGRAM_BALANCE_CHASSIS) ||
                       (selectedProgram == PROGRAM_BALANCE_FULL_COURSE)) {
                bool chassis_running;
                bool ball_control_running;

                /* 程序4和5共用底盘流程，同时复用第三题PID维持小球在O点。 */
                ball_control_running = Program3BalanceApp_Update();
                chassis_running = Program4ChassisApp_Update(
                        leftEncoderDelta,
                        rightEncoderDelta);
                if (chassis_running && ball_control_running) {
                    DL_GPIO_setPins(OUT_PUT_LED_PORT, OUT_PUT_LED_PIN);
                } else {
                    /* 任一控制层结束都停止另一层，避免底盘或步进单独继续运行。 */
                    Program3BalanceApp_Stop();
                    Program4ChassisApp_Stop();
                    DL_GPIO_clearPins(OUT_PUT_LED_PORT, OUT_PUT_LED_PIN);
                    Run_Flag = -1;
                    Main_UpdateRunFlagDisplay();
                }
            } else {
                /*
                 * 程序2在总距离前550计数进入减速区，基础速度由42降到20。
                 * 转向上限同步降为基础PWM的一半，防止停车前单侧电机突然冲高。
                 */
                lapEncoderCount = Main_AbsEncoderCount(leftEncoderTotal) +
                                  Main_AbsEncoderCount(rightEncoderTotal);
                if ((selectedProgram == PROGRAM_LINE_FOLLOW_LAP) &&
                    (lapEncoderCount >= LINE_FOLLOW_APPROACH_COUNT)) {
                    LineFollowApp_SetApproachLimits(
                        Main_CalculateApproachPwm(lapEncoderCount),
                        LINE_FOLLOW_APPROACH_SLEW_STEP,
                        LINE_FOLLOW_APPROACH_TURN_RATIO,
                        LINE_FOLLOW_APPROACH_TURN_SLEW_STEP);
                }
                if (LineFollowApp_Update()) {
                    DL_GPIO_setPins(OUT_PUT_LED_PORT, OUT_PUT_LED_PIN);
                } else {
                    DL_GPIO_clearPins(OUT_PUT_LED_PORT, OUT_PUT_LED_PIN);
                    if (LineFollowApp_IsFinished()) {
                        /* 终点锁定后停止计时，下一次按键才能开始新一圈。 */
                        Run_Flag = -1;
                        Main_UpdateRunFlagDisplay();
                    }
                }
            }
        } else {
            /* 停车时仍更新红外数据，方便无动力完成传感器静态观察。 */
            (void)Trace_Update();
            LineFollowApp_Stop();
            Program0StepperApp_Stop();
            Program3BalanceApp_Stop();
            Program4ChassisApp_Stop();
            if (selectedProgram == PROGRAM_STEPPER_DEBUG) {
                Main_UpdateProgram0StepperDisplay();
            } else if (selectedProgram == PROGRAM_BALL_BALANCE_STATIC) {
                Main_UpdateProgram3BalanceDisplay();
            }
            DL_GPIO_clearPins(OUT_PUT_LED_PORT, OUT_PUT_LED_PIN);
        }

        /* 先判断本周期是否发送VOFA，用于错开两种阻塞式输出。 */
        telemetryTick++;
        telemetryDue = (telemetryTick >= TELEMETRY_CONTROL_TICKS);
        if (telemetryDue) {
            telemetryTick = 0U;
        }

        /* 时间显示与VOFA错开，避免同一控制周期连续执行两次串行输出。 */
        runDeciseconds = runTimeTicks / 10U;
        if ((runDeciseconds != displayedDeciseconds) &&
            !telemetryDue) {
            displayedDeciseconds = runDeciseconds;
            Main_UpdateRunTimeDisplay(
                runDeciseconds,
                &displayedTimeTens);
        }

        /* 控制每10 ms运行，VOFA每10次控制后发送一帧。 */
        if (telemetryDue) {
            Main_SendTelemetry();
            if (selectedProgram == PROGRAM_BALL_BALANCE_STATIC) {
                Main_UpdateProgram3BalanceDisplay();
            }
        }
    }
}

/**
 * @brief 处理GPIOA左右轮编码器的GROUP1共享中断
 * @note Key3已关闭GPIO中断并改为主循环稳定电平轮询。
 */
void GROUP1_IRQHandler(void)
{
    switch (DL_Interrupt_getPendingGroup(DL_INTERRUPT_GROUP_1)) {
        case GPIO_MULTIPLE_GPIOA_INT_IIDX:
            BSP_Encoder_ProcessGPIOAInterrupt();
            break;

        default:
            break;
    }
}

/**
 * @brief 产生10 ms循迹控制节拍
 * @note  中断中只置位标志，I2C、控制计算和串口发送均留在主循环执行。
 */
void TIMER_0_INST_IRQHandler(void)
{
    if (DL_TimerA_getPendingInterrupt(TIMER_0_INST) ==
        DL_TIMERA_IIDX_LOAD) {
        /* 只累计实际运行时间，且中断节拍不受主循环阻塞影响。 */
        if ((Run_Flag == 1) && (runTimerFrozen == 0U)) {
            runTimeTicks++;
        }
        controlTickPending = 1U;
    }
}
