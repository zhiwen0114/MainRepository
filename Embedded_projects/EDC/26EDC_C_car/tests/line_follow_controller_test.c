#include "line_follow_controller.h"
#include "line_follow_profiles.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>

/** @brief 调试期变量，累计宿主测试失败数量 */
static uint32_t failure_count = 0U;

/**
 * @brief 检查浮点结果是否与预期值一致
 * @param actual 实际输出
 * @param expected 预期输出
 * @param message 失败时打印的测试项名称
 */
static void Check_Near(float actual, float expected, const char *message)
{
    if (fabsf(actual - expected) > 0.0001f) {
        failure_count++;
        printf("FAIL: %s, expected %.3f, actual %.3f\n", message, expected, actual);
    }
}

/**
 * @brief 创建与当前实车速度一致的测试配置
 * @param baseSlewStep 每周期基础PWM最大变化量
 * @param turnSlewStep 每周期转向PWM最大变化量
 * @return 用于独立宿主测试的控制器配置
 */
static LineFollowController_Init_Config_s Make_Config(
    float baseSlewStep,
    float turnSlewStep)
{
    LineFollowController_Init_Config_s config = {
        .center_position = 0.0f,
        .kp = 20.0f,
        .kd = 0.0f,
        .derivative_filter_alpha = 0.35f,
        .center_kp = 10.0f,
        .center_error_limit = 0.5f,
        .fast_error_limit = 0.5f,
        .medium_error_limit = 1.5f,
        .slow_error_limit = 2.5f,
        .fast_pwm = 42.0f,
        .medium_pwm = 34.0f,
        .slow_pwm = 26.0f,
        .minimum_pwm = 22.0f,
        .maximum_pwm = 90.0f,
        .maximum_turn_pwm = 30.0f,
        .base_slew_step = baseSlewStep,
        .turn_slew_step = turnSlewStep,
    };

    return config;
}

/**
 * @brief 验证共享配置没有改变第二题，并确保平衡配置只降低纵向速度
 * @note 程序4应保持第二题的误差分档、PD增益、转向上限和转向斜坡。
 */
static void Check_Shared_Profiles(void)
{
    const LineFollowController_Init_Config_s *question2;
    const LineFollowController_Init_Config_s *balance;

    question2 = LineFollowProfiles_GetQuestion2();
    balance = LineFollowProfiles_GetBalance();

    /* 第二题原有四档速度和两个斜坡必须保持实车验证值。 */
    Check_Near(question2->fast_pwm, 42.0f, "question2 fast PWM");
    Check_Near(question2->medium_pwm, 34.0f, "question2 medium PWM");
    Check_Near(question2->slow_pwm, 26.0f, "question2 slow PWM");
    Check_Near(question2->minimum_pwm, 22.0f, "question2 minimum PWM");
    Check_Near(question2->base_slew_step, 3.0f, "question2 base slew");
    Check_Near(question2->turn_slew_step, 10.0f, "question2 turn slew");

    /* 平衡配置只降低基础速度和纵向斜坡，转向能力完整复用第二题。 */
    Check_Near(balance->fast_pwm, 30.0f, "balance fast PWM");
    Check_Near(balance->medium_pwm, 26.0f, "balance medium PWM");
    Check_Near(balance->slow_pwm, 23.0f, "balance slow PWM");
    Check_Near(balance->minimum_pwm, 22.0f, "balance minimum PWM");
    Check_Near(balance->base_slew_step, 0.30f, "balance base slew");
    Check_Near(balance->kp, question2->kp, "balance reuses Kp");
    Check_Near(balance->kd, question2->kd, "balance reuses Kd");
    Check_Near(balance->center_kp, question2->center_kp, "balance reuses center Kp");
    Check_Near(balance->maximum_turn_pwm,
               question2->maximum_turn_pwm,
               "balance reuses maximum turn PWM");
    Check_Near(balance->turn_slew_step,
               question2->turn_slew_step,
               "balance reuses turn slew");
}

/**
 * @brief 验证中心软增益、固定转向上限和各误差档位
 * @note  该测试关闭两种斜坡，直接检查静态映射结果。
 */
static void Check_Static_Mapping(void)
{
    LineFollowController controller = {0};
    LineFollowController_Output_s output = {0};
    LineFollowController_Init_Config_s config = Make_Config(100.0f, 100.0f);

    (void)LineFollowController_Init(&controller, &config);

    (void)LineFollowController_Update(&controller, 0.0f, 1U, &output);
    Check_Near(output.base_pwm, 42.0f, "center base PWM");
    Check_Near(output.left_pwm, 42.0f, "center left PWM");
    Check_Near(output.right_pwm, 42.0f, "center right PWM");

    /* 中心探头切换时使用kp=10，避免以过大差速追赶离散误差。 */
    (void)LineFollowController_Update(&controller, 0.5f, 1U, &output);
    Check_Near(output.turn_pwm, 5.0f, "center soft gain turn PWM");
    Check_Near(output.left_pwm, 47.0f, "center right error left PWM");
    Check_Near(output.right_pwm, 37.0f, "center right error right PWM");

    (void)LineFollowController_Update(&controller, 1.5f, 1U, &output);
    Check_Near(output.base_pwm, 34.0f, "medium error base PWM");
    Check_Near(output.turn_pwm, 30.0f, "medium error turn PWM");
    Check_Near(output.left_pwm, 64.0f, "medium error outside wheel PWM");
    Check_Near(output.right_pwm, 4.0f, "medium error inside wheel PWM");

    /* 大偏差的转向上限独立于基础PWM，避免弯道内转向力随降速一起下降。 */
    (void)LineFollowController_Update(&controller, 2.0f, 1U, &output);
    Check_Near(output.base_pwm, 26.0f, "large error base PWM");
    Check_Near(output.turn_pwm, 30.0f, "fixed maximum turn PWM");
    Check_Near(output.left_pwm, 56.0f, "large error outside wheel PWM");
    Check_Near(output.right_pwm, 0.0f, "large error inside wheel does not reverse");

    (void)LineFollowController_Update(&controller, 3.5f, 1U, &output);
    Check_Near(output.base_pwm, 22.0f, "edge error base PWM");
    Check_Near(output.turn_pwm, 30.0f, "edge error fixed turn PWM");
    Check_Near(output.left_pwm, 52.0f, "edge error outside wheel PWM");
    Check_Near(output.right_pwm, 0.0f, "edge error inside wheel does not reverse");

    (void)LineFollowController_Update(&controller, 0.0f, 0U, &output);
    Check_Near(output.left_pwm, 0.0f, "invalid line stops left wheel");
    Check_Near(output.right_pwm, 0.0f, "invalid line stops right wheel");
}

/**
 * @brief 验证滤波Kd在弯道退出时提前削弱转向量
 * @note  微分使用每10 ms误差变化量；测试关闭斜坡影响，
 *        只检查首样本、连续回正、衰减和复位行为。
 */
static void Check_Filtered_Derivative_Damping(void)
{
    LineFollowController controller = {0};
    LineFollowController_Output_s output = {0};
    LineFollowController_Init_Config_s config = Make_Config(100.0f, 100.0f);

    config.kd = 12.0f;
    (void)LineFollowController_Init(&controller, &config);

    /* 首个有效样本只建立历史，不得把初始误差当作快速变化。 */
    (void)LineFollowController_Update(&controller, 2.0f, 1U, &output);
    Check_Near(output.turn_pwm, 30.0f, "first sample has no derivative kick");

    /* delta=-0.5、alpha=0.35时滤波差分为-0.175，Kd贡献为-2.1 PWM。 */
    (void)LineFollowController_Update(&controller, 1.5f, 1U, &output);
    Check_Near(output.turn_pwm, 27.9f, "derivative reduces turn while returning");

    /* 第二次delta=-0.5后滤波差分为-0.28875，继续提前释放原方向转向。 */
    (void)LineFollowController_Update(&controller, 1.0f, 1U, &output);
    Check_Near(output.turn_pwm, 16.535f, "filtered derivative damps second return step");

    /* 误差保持不变后差分逐步回到0，不改变最终P控制稳态值。 */
    (void)LineFollowController_Update(&controller, 1.0f, 1U, &output);
    Check_Near(output.turn_pwm, 17.74775f, "derivative decays at constant error");

    (void)LineFollowController_Update(&controller, 0.0f, 0U, &output);
    (void)LineFollowController_Update(&controller, 1.5f, 1U, &output);
    Check_Near(output.turn_pwm, 30.0f, "reset clears derivative history");
}

/**
 * @brief 验证基础速度慢变化且转向差速快变化
 * @note  基础PWM以3为步长抑制前后抽动，转向PWM以10为步长及时回正。
 */
static void Check_Separated_Slew(void)
{
    LineFollowController controller = {0};
    LineFollowController_Output_s output = {0};
    LineFollowController_Init_Config_s config = Make_Config(3.0f, 10.0f);
    uint8_t update_count;

    (void)LineFollowController_Init(&controller, &config);
    (void)LineFollowController_Update(&controller, 0.0f, 1U, &output);
    Check_Near(output.base_pwm, 3.0f, "first base PWM slew step");
    Check_Near(output.left_pwm, 3.0f, "first left PWM");
    Check_Near(output.right_pwm, 3.0f, "first right PWM");

    for (update_count = 1U; update_count < 14U; update_count++) {
        (void)LineFollowController_Update(&controller, 0.0f, 1U, &output);
    }
    Check_Near(output.base_pwm, 42.0f, "base PWM reaches fast target");

    (void)LineFollowController_Update(&controller, 1.5f, 1U, &output);
    Check_Near(output.base_pwm, 39.0f, "base PWM changes by slow step");
    Check_Near(output.turn_pwm, 10.0f, "turn PWM changes by fast step");
    Check_Near(output.left_pwm, 49.0f, "separated slew left PWM");
    Check_Near(output.right_pwm, 29.0f, "separated slew right PWM");

    (void)LineFollowController_Update(&controller, 0.0f, 0U, &output);
    Check_Near(output.base_pwm, 0.0f, "invalid line clears base slew");
    Check_Near(output.turn_pwm, 0.0f, "invalid line clears turn slew");
    Check_Near(output.left_pwm, 0.0f, "invalid line bypasses slew and stops left");
    Check_Near(output.right_pwm, 0.0f, "invalid line bypasses slew and stops right");
}

/**
 * @brief 验证终点前限速只压低基础速度，不削弱循迹转向
 * @note  终点阶段使用独立基础速度斜坡，每10 ms最多变化1。
 */
static void Check_Runtime_Base_Limit(void)
{
    LineFollowController controller = {0};
    LineFollowController_Output_s output = {0};
    LineFollowController_Init_Config_s config = Make_Config(3.0f, 100.0f);
    uint8_t update_count;

    (void)LineFollowController_Init(&controller, &config);
    for (update_count = 0U; update_count < 14U; update_count++) {
        (void)LineFollowController_Update(&controller, 0.0f, 1U, &output);
    }
    Check_Near(output.base_pwm, 42.0f, "base PWM before runtime limit");

    LineFollowController_SetApproachLimits(
        &controller, 24.0f, 1.0f, 2.0f, 100.0f);
    (void)LineFollowController_Update(&controller, 0.0f, 1U, &output);
    Check_Near(output.base_pwm, 41.0f, "runtime limit uses separate base slew");

    for (update_count = 0U; update_count < 17U; update_count++) {
        (void)LineFollowController_Update(&controller, 0.0f, 1U, &output);
    }
    Check_Near(output.base_pwm, 24.0f, "runtime base limit target");

    (void)LineFollowController_Update(&controller, 1.5f, 1U, &output);
    Check_Near(output.base_pwm, 24.0f, "turn keeps runtime base limit");
    Check_Near(output.turn_pwm, 30.0f, "runtime limit keeps turn PWM");
    Check_Near(output.left_pwm, 54.0f, "limited outside wheel PWM");
    Check_Near(output.right_pwm, 0.0f, "limited inside wheel does not reverse");

    LineFollowController_ClearApproachLimits(&controller);
    (void)LineFollowController_Update(&controller, 0.0f, 1U, &output);
    Check_Near(output.base_pwm, 27.0f, "clear limit restores speed smoothly");
}

/**
 * @brief 验证终点阶段的基础速度目标只降不升
 * @note 弯道档位曾把目标压低后，即使车身回正且里程上限更高，
 *       基础速度也不得再次升高；短暂丢线复位后仍允许从0重新起步。
 */
static void Check_Decrease_Only_Base_Target(void)
{
    LineFollowController controller = {0};
    LineFollowController_Output_s output = {0};
    LineFollowController_Init_Config_s config = Make_Config(100.0f, 100.0f);

    (void)LineFollowController_Init(&controller, &config);
    (void)LineFollowController_Update(&controller, 0.0f, 1U, &output);
    Check_Near(output.base_pwm, 42.0f, "normal mode reaches fast PWM");

    /* 大偏差先把基础目标压到最低档22。 */
    LineFollowController_SetApproachLimits(
        &controller, 40.0f, 100.0f, 2.0f, 100.0f);
    (void)LineFollowController_Update(&controller, 3.5f, 1U, &output);
    Check_Near(output.base_pwm, 22.0f, "approach curve lowers base PWM");

    /* 回正后的规划上限仍为38，但基础目标必须保持22，不能重新加速。 */
    LineFollowController_SetApproachLimits(
        &controller, 38.0f, 100.0f, 2.0f, 100.0f);
    (void)LineFollowController_Update(&controller, 0.0f, 1U, &output);
    Check_Near(output.base_pwm, 22.0f, "approach base PWM never rises");

    /* 丢线清零后按当前规划上限重新起步，不能被只降不升状态锁死。 */
    (void)LineFollowController_Update(&controller, 0.0f, 0U, &output);
    LineFollowController_SetApproachLimits(
        &controller, 37.0f, 1.0f, 2.0f, 100.0f);
    (void)LineFollowController_Update(&controller, 0.0f, 1U, &output);
    Check_Near(output.base_pwm, 1.0f, "approach restarts after invalid line");
    (void)LineFollowController_Update(&controller, 0.0f, 1U, &output);
    Check_Near(output.base_pwm, 2.0f, "approach restart is not locked");
}

/**
 * @brief 验证终点阶段按基础PWM比例限制转向差速
 * @note 基础PWM为18且比例为0.5时，转向最多为9；转向每周期最多变化2，
 *       防止横线附近误差跳变使单侧电机突然输出接近48。
 */
static void Check_Approach_Turn_Limit(void)
{
    LineFollowController controller = {0};
    LineFollowController_Output_s output = {0};
    LineFollowController_Init_Config_s config = Make_Config(100.0f, 100.0f);
    uint8_t update_count;

    (void)LineFollowController_Init(&controller, &config);
    (void)LineFollowController_Update(&controller, 0.0f, 1U, &output);
    LineFollowController_SetApproachLimits(
        &controller, 18.0f, 100.0f, 0.5f, 2.0f);

    /* 大偏差时理论转向为30，但终点阶段首周期只能从0增加到2。 */
    (void)LineFollowController_Update(&controller, 3.5f, 1U, &output);
    Check_Near(output.base_pwm, 18.0f, "approach turn test base PWM");
    Check_Near(output.turn_pwm, 2.0f, "approach turn uses separate slew");
    Check_Near(output.left_pwm, 20.0f, "approach first outside wheel PWM");
    Check_Near(output.right_pwm, 16.0f, "approach first inside wheel PWM");

    for (update_count = 0U; update_count < 4U; update_count++) {
        (void)LineFollowController_Update(&controller, 3.5f, 1U, &output);
    }
    Check_Near(output.turn_pwm, 9.0f, "approach turn is half of base PWM");
    Check_Near(output.left_pwm, 27.0f, "approach outside wheel is limited");
    Check_Near(output.right_pwm, 9.0f, "approach inside wheel keeps driving");

    /* 误差换向时转向量只能从9降到7，不允许单周期跳向另一侧。 */
    (void)LineFollowController_Update(&controller, -3.5f, 1U, &output);
    Check_Near(output.turn_pwm, 7.0f, "approach turn reversal uses slew");
    Check_Near(output.left_pwm, 25.0f, "approach reversal left PWM");
    Check_Near(output.right_pwm, 11.0f, "approach reversal right PWM");
}

int main(void)
{
    Check_Shared_Profiles();
    Check_Static_Mapping();
    Check_Separated_Slew();
    Check_Filtered_Derivative_Damping();
    Check_Runtime_Base_Limit();
    Check_Decrease_Only_Base_Target();
    Check_Approach_Turn_Limit();

    if (failure_count != 0U) {
        printf("line follow controller: %lu failures\n", (unsigned long)failure_count);
        return 1;
    }

    printf("line follow controller: all tests passed\n");
    return 0;
}
