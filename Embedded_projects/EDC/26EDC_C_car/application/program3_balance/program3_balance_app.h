#ifndef PROGRAM3_BALANCE_APP_H
#define PROGRAM3_BALANCE_APP_H

#include <stdbool.h>
#include <stdint.h>

/** @brief 程序3对外显示和VOFA使用的完整状态。 */
typedef struct {
    int16_t received_pixel;        /**< K230最后一帧未经毫米换算的原始像素。 */
    uint8_t received_valid;        /**< K230最后一帧中直接携带的valid字段。 */
    uint8_t received_frame_id;     /**< K230最后一帧中直接携带的frame_id。 */
    float target_position_mm;
    float current_position_mm;
    float error_mm;
    float ball_velocity_mm_per_second;
    float pipe_target_angle_degrees; /**< PID输出的绝对电机目标角度。 */
    int32_t pipe_commanded_pulses;
    int32_t pipe_actual_pulses;   /**< E0 36实际角度换算的位置脉冲。 */
    float pipe_actual_angle_degrees; /**< E0 36实际电机轴角度。 */
    uint8_t stage;
    uint8_t vision_valid;
    uint8_t calibration_valid;
    uint8_t running;
    uint8_t finished;
    uint8_t communication_errors;
    uint8_t vision_age_ticks;
    uint8_t control_ready;        /**< 程序启动后置1，表示允许执行小球控制。 */
} Program3BalanceStatus_s;

/** @brief 初始化视觉解析、第三题控制器和步进状态。 */
void Program3BalanceApp_Init(void);

/** @brief 每10ms从UART3环形缓冲区取走数据，无论当前选择哪个程序都应调用。 */
void Program3BalanceApp_ServiceVision(void);

/** @brief 启动程序3的O点到正5cm、再到负5cm正式流程。 */
void Program3BalanceApp_Start(void);

/** @brief 启动程序4/5使用的O点保持控制，不执行正负5cm目标切换。 */
void Program3BalanceApp_StartZeroHold(void);

/** @brief 每10ms推进小球控制；通信失败只重试，false仅表示应用未运行。 */
bool Program3BalanceApp_Update(void);

/** @brief Key2停止程序3并向步进驱动器发送一次停止命令。 */
void Program3BalanceApp_Stop(void);

/** @brief 复制当前控制、视觉和执行机构状态。 */
void Program3BalanceApp_GetStatus(Program3BalanceStatus_s *status);

#endif
