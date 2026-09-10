#ifndef BALL_BALANCE_CONTROLLER_H
#define BALL_BALANCE_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

/** @brief 第三题规定的钢球运动阶段。 */
typedef enum {
    BALL_BALANCE_STAGE_IDLE = 0U,
    BALL_BALANCE_STAGE_MOVE_POSITIVE = 1U,
    BALL_BALANCE_STAGE_MOVE_NEGATIVE = 2U,
    BALL_BALANCE_STAGE_HOLD_NEGATIVE = 3U,
    BALL_BALANCE_STAGE_HOLD_ZERO = 4U
} BallBalanceStage_e;

/** @brief 钢球外环PID和到达判定参数。 */
typedef struct {
    float kp_degrees_per_mm; /**< 每1mm位置误差转换为多少电机轴角度。 */
    float ki_degrees_per_mm_second; /**< 位置误差积分转换为电机轴角度。 */
    float integral_limit_degrees; /**< 积分项允许输出的最大绝对角度。 */
    float kd_degrees_per_mm_per_second; /**< 每1mm/s球速产生多少制动角度。 */
    float output_limit_degrees; /**< PID绝对目标角度的最大绝对值。 */
    float position_filter_alpha; /**< 位置低通中新测量的权重，范围0..1。 */
    float velocity_filter_alpha; /**< 速度低通中新差分速度的权重，范围0..1。 */
    float arrival_tolerance_mm; /**< 正式流程允许判定到达的误差范围。 */
    uint8_t arrival_frames; /**< 到达条件需要连续满足的新视觉帧数。 */
    int8_t pipe_direction_sign; /**< 球坐标与Key1上升方向关系，只取+1或-1。 */
} BallBalanceConfig_s;

/** @brief 控制器内部状态，由应用持有但不直接修改。 */
typedef struct {
    BallBalanceConfig_s config; /**< 初始化时复制的固定调参项。 */
    BallBalanceStage_e stage; /**< 当前目标阶段，零点调试时固定为HOLD_ZERO。 */
    float filtered_position_mm; /**< 位置低通后的当前球坐标。 */
    float previous_position_mm; /**< 上一新帧位置，用于计算原始速度。 */
    float filtered_velocity_mm_per_second; /**< 独立低通后的制动速度反馈。 */
    float integral_error_mm_seconds; /**< 位置误差随时间的积分累计值。 */
    uint8_t filter_initialized; /**< 0表示下一帧只初始化，不做速度差分。 */
    uint8_t arrival_count; /**< 连续进入目标误差范围的帧计数。 */
    uint8_t finished; /**< 正式第三题完成后锁存为1。 */
} BallBalanceController_s;

/** @brief 每次获得新视觉帧后输出的球位置和水管目标。 */
typedef struct {
    float target_position_mm;
    float current_position_mm;
    float error_mm;
    float velocity_mm_per_second;
    float pipe_target_angle_degrees; /**< 相对硬件零点的绝对电机目标角度。 */
    BallBalanceStage_e stage;
    uint8_t finished;
} BallBalanceOutput_s;

/**
 * @brief 使用-5cm、O、+5cm三个像素点分段换算实际位置
 * @note 分段换算允许摄像头存在轻微透视，且兼容任意像素增长方向。
 */
bool BallBalanceController_PixelToMm(int16_t ball_pixel,
                                     int16_t minus_5cm_pixel,
                                     int16_t zero_pixel,
                                     int16_t plus_5cm_pixel,
                                     float *position_mm);

/** @brief 初始化控制器参数并保持空闲。 */
void BallBalanceController_Init(BallBalanceController_s *controller,
                                const BallBalanceConfig_s *config);

/** @brief 从第三题第一阶段重新开始，清除滤波和到达计数。 */
void BallBalanceController_Start(BallBalanceController_s *controller);

/** @brief 调试阶段只维持O点，不执行正负5cm目标切换。 */
void BallBalanceController_StartZeroHold(BallBalanceController_s *controller);

/**
 * @brief 输入一帧新位置并更新PD、水管目标和阶段
 * @param sample_period_seconds 本帧与上一新帧间隔，单位秒
 */
void BallBalanceController_Update(BallBalanceController_s *controller,
                                  float measured_position_mm,
                                  float sample_period_seconds,
                                  BallBalanceOutput_s *output);

#endif
