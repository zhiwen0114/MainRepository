#include "program4_chassis_app.h"

#include "Trace.h"
#include "line_follow_controller.h"
#include "line_follow_profiles.h"
#include "motor.h"

#include <stddef.h>

/** @brief 起点和一圈终点横线至少需要同时检测到4个黑色探头。 */
#define PROGRAM45_CROSS_LINE_MIN_SENSORS 4U

/**
 * @brief 完成一整圈后继续行驶的编码器计数和
 * @note 当前取整圈21012的四分之一约5250；实际停止位置只需修改此值。
 */
#define PROGRAM45_AFTER_LAP_DISTANCE_COUNT 5250U

/** @brief 起步斜坡每个10ms周期增加的PWM，和基础速度斜坡保持一致。 */
#define PROGRAM45_STARTUP_PWM_STEP 0.30f

/** @brief 单轮PWM上限，与循迹控制器配置保持一致。 */
#define PROGRAM45_MOTOR_MAXIMUM_PWM 90.0f

typedef struct {
    uint8_t initialized;
    uint8_t running;
    uint8_t has_left_start;
    uint8_t startup_ramp_active;
    uint8_t lap_completed;
    uint8_t finished;
    float startup_pwm;
    uint32_t distance_count;
    uint32_t after_lap_distance_count;
} Program4ChassisContext;

/** @brief 程序4独立控制器，避免与第二题的运行历史互相影响。 */
static LineFollowController program4Controller;

/** @brief 保存当前左右轮、基础速度和差速，供电机输出及状态显示使用。 */
static LineFollowController_Output_s program4Output;

/** @brief 保存程序4和5共用的圈数阶段、运行标志及编码器累计值。 */
static Program4ChassisContext program4Context;

static uint32_t Program4_AbsEncoderDelta(int32_t delta)
{
    return (delta >= 0) ? (uint32_t)delta : (uint32_t)(-delta);
}

static void Program4_SetMotorOutput(void)
{
    float startupBoost = 0.0f;
    float leftPwm;
    float rightPwm;

    /* 起步阶段只按固定斜坡限制基础PWM，不根据首个编码器脉冲跳变。 */
    if ((program4Context.running != 0U) &&
        (program4Context.startup_ramp_active != 0U) &&
        (program4Output.base_pwm > 0.0f)) {
        startupBoost = program4Context.startup_pwm -
                       program4Output.base_pwm;
    }

    leftPwm = program4Output.left_pwm + startupBoost;
    rightPwm = program4Output.right_pwm + startupBoost;
    if (leftPwm > PROGRAM45_MOTOR_MAXIMUM_PWM) {
        leftPwm = PROGRAM45_MOTOR_MAXIMUM_PWM;
    }
    if (rightPwm > PROGRAM45_MOTOR_MAXIMUM_PWM) {
        rightPwm = PROGRAM45_MOTOR_MAXIMUM_PWM;
    }
    if (leftPwm < 0.0f) {
        leftPwm = 0.0f;
    }
    if (rightPwm < 0.0f) {
        rightPwm = 0.0f;
    }

    motor_Set_Left((int8_t)(leftPwm + 0.5f));
    motor_Set_Right((int8_t)(rightPwm + 0.5f));

    if (program4Context.startup_ramp_active != 0U) {
        const LineFollowController_Init_Config_s *config =
            LineFollowProfiles_GetBalance();

        program4Context.startup_pwm += PROGRAM45_STARTUP_PWM_STEP;
        if (program4Context.startup_pwm >= config->fast_pwm) {
            program4Context.startup_pwm = config->fast_pwm;
            program4Context.startup_ramp_active = 0U;
        }
    }
}

static void Program4_ClearTrackingOutput(void)
{
    /*
     * 红外异常时立即清零电机和控制器历史，但保留running标志。
     * 红外恢复后可从0重新平滑起步，仍由Key2决定整次程序何时结束。
     */
    (void)LineFollowController_Update(
        &program4Controller,
        0.0f,
        0U,
        &program4Output);
    motor_Set_Left(0);
    motor_Set_Right(0);
}

/**
 * @brief 起点遮挡期间保持直行启动
 * @note 尚未确认离开起点时，停止线可能被识别为无效图案；此时不能清零
 *       电机，否则小车会卡在起点，必须人工推动后才重新进入窄线循迹。
 */
static void Program4_DriveStraightDuringStart(void)
{
    (void)LineFollowController_Update(
        &program4Controller,
        0.0f,
        1U,
        &program4Output);
    Program4_SetMotorOutput();
}

void Program4ChassisApp_Init(void)
{
    /* 程序4使用平衡低速配置，转向响应与第二题完全相同。 */
    program4Context.initialized = LineFollowController_Init(
        &program4Controller,
        LineFollowProfiles_GetBalance()) ? 1U : 0U;
    program4Context.running = 0U;
    program4Context.has_left_start = 0U;
    program4Context.startup_ramp_active = 1U;
    program4Context.lap_completed = 0U;
    program4Context.finished = 0U;
    program4Context.startup_pwm =
        LineFollowProfiles_GetBalance()->minimum_pwm;
    program4Context.distance_count = 0U;
    program4Context.after_lap_distance_count = 0U;
    Program4_ClearTrackingOutput();
}

void Program4ChassisApp_Start(void)
{
    /* 每次启动清除上次PD和斜坡历史，保证多次试验的初始条件一致。 */
    LineFollowController_Reset(&program4Controller);
    program4Context.running = program4Context.initialized;
    program4Context.has_left_start = 0U;
    program4Context.startup_ramp_active = 1U;
    program4Context.lap_completed = 0U;
    program4Context.finished = 0U;
    program4Context.startup_pwm =
        LineFollowProfiles_GetBalance()->minimum_pwm;
    program4Context.distance_count = 0U;
    program4Context.after_lap_distance_count = 0U;
    Program4_ClearTrackingOutput();
}

bool Program4ChassisApp_Update(int32_t left_encoder_delta,
                               int32_t right_encoder_delta)
{
    Trace_Result_s traceResult;
    float tracePosition;
    uint32_t encoderDeltaCount;

    if (program4Context.running == 0U) {
        return false;
    }

    /* 左右轮取绝对值后求和，消除安装方向不同对路程累计的影响。 */
    encoderDeltaCount = Program4_AbsEncoderDelta(left_encoder_delta) +
                        Program4_AbsEncoderDelta(right_encoder_delta);
    program4Context.distance_count += encoderDeltaCount;

    /*
     * 第二次经过起点横线代表一圈完成；从下一周期开始单独累计追加路程。
     * 达到5250后锁定完成并零PWM，主循环收到false后自动切回停止状态。
     */
    if (program4Context.lap_completed != 0U) {
        program4Context.after_lap_distance_count += encoderDeltaCount;
        if (program4Context.after_lap_distance_count >=
            PROGRAM45_AFTER_LAP_DISTANCE_COUNT) {
            program4Context.finished = 1U;
            Program4ChassisApp_Stop();
            return false;
        }
    }

    /* 通信失败、丢线或异常图案时暂停电机，传感器恢复后继续运行。 */
    if (!Trace_Update()) {
        if (program4Context.has_left_start == 0U) {
            /* 起点停止线或首次采样异常不停车，继续直行驶离起点。 */
            Program4_DriveStraightDuringStart();
        } else {
            Program4_ClearTrackingOutput();
        }
        return true;
    }

    Trace_GetLastResult(&traceResult);

    /*
     * 上电起点横线只按零误差直行；离开起点并见过普通线路后再次检测到
     * 4个及以上黑色探头，才把它识别为完整一圈的终点横线，但此时不停车。
     */
    if (traceResult.active_count >= PROGRAM45_CROSS_LINE_MIN_SENSORS) {
        if ((program4Context.has_left_start != 0U) &&
            (program4Context.lap_completed == 0U)) {
            program4Context.lap_completed = 1U;
            program4Context.after_lap_distance_count = 0U;
        }
        tracePosition = 0.0f;
    } else if (traceResult.status == TRACE_LINE_STATUS_VALID) {
        /*
         * 车轮尚未真正运动时不确认离开起点，避免静止时窄线与停止线
         * 交替识别造成错误的一圈完成判断。
         */
        if (program4Context.startup_ramp_active == 0U) {
            program4Context.has_left_start = 1U;
        }
        tracePosition = traceResult.position;
    } else {
        if (program4Context.has_left_start == 0U) {
            /* 起点大面积遮挡暂时无法算位置时，按零偏差继续直行。 */
            Program4_DriveStraightDuringStart();
        } else {
            Program4_ClearTrackingOutput();
        }
        return true;
    }

    /* 横线按零偏差驶离，普通线路继续使用第二题同款滤波PD及时回正。 */
    if (!LineFollowController_Update(
            &program4Controller,
            tracePosition,
            1U,
            &program4Output)) {
        Program4ChassisApp_Stop();
        return false;
    }

    Program4_SetMotorOutput();
    return true;
}

void Program4ChassisApp_Stop(void)
{
    /* 人工停止和自动完成共用安全零输出，只有重新按Key2才会清除完成状态。 */
    program4Context.running = 0U;
    Program4_ClearTrackingOutput();
}

void Program4ChassisApp_GetStatus(Program4ChassisApp_Status_s *status)
{
    if (status == NULL) {
        return;
    }

    status->stage_distance_count = program4Context.distance_count;
    status->stage_number = (program4Context.lap_completed == 0U) ? 1U : 2U;
    status->stage_count = 2U;
    status->command_pwm = (uint8_t)(program4Output.base_pwm + 0.5f);
    status->running = program4Context.running;
    status->finished = program4Context.finished;
}
