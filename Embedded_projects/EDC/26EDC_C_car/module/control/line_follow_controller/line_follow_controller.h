/**
 ******************************************************************************
 * @file    line_follow_controller.h
 * @author  Xun Wei
 * @brief   循迹滤波PD控制器结构体与接口声明
 * @note    本文件属于module层，只把线路位置转换为左右轮PWM目标，
 *          不读取红外、不访问电机，也不依赖具体MCU。
 ******************************************************************************
 */

#ifndef LINE_FOLLOW_CONTROLLER_H
#define LINE_FOLLOW_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief 最简循迹控制器初始化配置
 * @note 误差越大时依次使用更低的基础PWM，以降低弯道速度；转向上限独立配置，
 *       左右轮混合后最低限幅为0，因此正常循迹不允许车轮反转。
 */
typedef struct
{
    float center_position;    /**< 车辆物理居中时的线路位置，单位为探头间距 */
    float kp;                 /**< 离开中心区后的位置误差到转向PWM比例系数 */
    float kd;                 /**< 每10 ms误差变化量到转向PWM的微分系数 */
    float derivative_filter_alpha; /**< 差分低通滤波新数据权重，范围0..1 */
    float center_kp;          /**< 中心区转向比例系数，用于减小中间探头切换引起的摆动 */
    float center_error_limit; /**< 使用中心比例系数的误差绝对值上限 */
    float fast_error_limit;   /**< 使用高速档的误差绝对值上限 */
    float medium_error_limit; /**< 使用中速档的误差绝对值上限 */
    float slow_error_limit;   /**< 使用低速档的误差绝对值上限 */
    float fast_pwm;           /**< 居中或轻微偏离时的基础PWM */
    float medium_pwm;         /**< 中等偏离时的基础PWM */
    float slow_pwm;           /**< 较大偏离时的基础PWM */
    float minimum_pwm;        /**< 接近最外侧探头时的最低基础PWM */
    float maximum_pwm;        /**< 单轮允许的最大PWM */
    float maximum_turn_pwm;   /**< 转向差速绝对值上限，独立于当前基础PWM */
    float base_slew_step;     /**< 每次更新基础PWM允许变化的最大值 */
    float turn_slew_step;     /**< 每次更新转向PWM允许变化的最大值 */
} LineFollowController_Init_Config_s;

/**
 * @brief 最简循迹控制器运行实例
 * @note 配置与上次左右轮输出由实例独立持有，便于后续创建不同速度模式。
 */
typedef struct
{
    LineFollowController_Init_Config_s config; /**< 初始化配置的内部副本 */
    float last_base_pwm;                       /**< 上次基础PWM，慢变化以抑制前后抽动 */
    float last_turn_pwm;                       /**< 上次转向PWM，快变化以缩短弯后回正滞后 */
    float last_error;                          /**< 上次有效位置误差，用于计算每10 ms变化量 */
    float filtered_error_delta;                /**< 低通滤波后的误差变化量 */
    float base_pwm_limit;                      /**< 运行时基础PWM上限，用于终点前平滑减速 */
    float base_pwm_slew_step;                  /**< 当前基础PWM变化步长，可在终点阶段单独降低 */
    float base_pwm_target_ceiling;             /**< 终点阶段已经出现过的最低基础PWM目标 */
    float turn_pwm_base_ratio;                 /**< 终点转向上限占当前基础PWM的比例 */
    float turn_pwm_slew_step;                  /**< 当前转向PWM变化步长 */
    uint8_t initialized;                       /**< 0表示未初始化，非0表示可以更新 */
    uint8_t error_initialized;                 /**< 0表示尚无历史误差，首样本只建立历史 */
    uint8_t base_pwm_decrease_only;            /**< 非0表示基础PWM目标只允许保持或降低 */
} LineFollowController;

/**
 * @brief 最简循迹控制器本次输出
 */
typedef struct
{
    float error;     /**< 相对物理中心的位置误差，单位为探头间距 */
    float base_pwm;  /**< 独立斜坡处理后的当前基础PWM */
    float turn_pwm;  /**< 独立斜坡处理后的转向PWM，正值表示左轮更快 */
    float left_pwm;  /**< 基础与转向混合后的左轮PWM，范围0..maximum_pwm */
    float right_pwm; /**< 基础与转向混合后的右轮PWM，范围0..maximum_pwm */
} LineFollowController_Output_s;

/**
 * @brief 初始化最简循迹控制器
 * @param instance 调用者持有的运行实例，不允许为空
 * @param config 初始化配置，只在调用期间读取，不允许为空
 * @retval true 初始化完成
 * @retval false instance或config为空
 */
bool LineFollowController_Init(
    LineFollowController *instance,
    const LineFollowController_Init_Config_s *config);

/**
 * @brief 清零基础PWM与转向PWM斜坡状态
 * @param instance 已初始化的运行实例，不允许为空
 * @note 停车、丢线或重新开始测试时调用，避免沿用上次运动命令。
 */
void LineFollowController_Reset(LineFollowController *instance);

/**
 * @brief 设置终点减速阶段的基础与转向限制
 * @param instance 已初始化的运行实例，不允许为空
 * @param maximumBasePwm 基础PWM上限，自动限制到0..maximum_pwm
 * @param basePwmSlewStep 本阶段每次更新基础PWM允许的最大变化量
 * @param maximumTurnBaseRatio 转向PWM上限占当前基础PWM的比例
 * @param turnPwmSlewStep 本阶段每次更新转向PWM允许的最大变化量
 * @note 调用后进入终点只减速模式：基础速度目标只允许保持或降低，
 *       转向差速按当前基础PWM同比降低，避免低速时单侧电机突然冲高。
 */
void LineFollowController_SetApproachLimits(
    LineFollowController *instance,
    float maximumBasePwm,
    float basePwmSlewStep,
    float maximumTurnBaseRatio,
    float turnPwmSlewStep);

/**
 * @brief 清除终点减速阶段的基础与转向限制
 * @param instance 已初始化的运行实例，不允许为空
 * @note 清除后恢复配置中的正常基础速度和转向参数。
 */
void LineFollowController_ClearApproachLimits(LineFollowController *instance);

/**
 * @brief 根据线路位置计算一次左右轮PWM
 * @param instance 已初始化的运行实例，不允许为空
 * @param position 当前线路位置，范围通常为-3.5..3.5
 * @param lineValid 非0表示位置有效，0表示丢线或图案无效并立即停车
 * @param output 调用者持有的输出，不允许为空
 * @retval true 本次更新完成
 * @retval false 指针为空或实例未初始化
 * @note 本函数应按10 ms固定周期调用。微分系数与该周期绑定；
 *       基础PWM和转向PWM分别执行斜坡；
 *       无效线路绕过斜坡立即输出0，保证丢线时优先停车。
 */
bool LineFollowController_Update(
    LineFollowController *instance,
    float position,
    uint8_t lineValid,
    LineFollowController_Output_s *output);

#endif
