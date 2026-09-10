//
// Created by YZW on 2026/7/20.
//

#ifndef J4340_MYFIRSTTRY_DM_MOTOR_H
#define J4340_MYFIRSTTRY_DM_MOTOR_H

#include "../Core/Inc/main.h"
#include "../BSP/can_bus.h"

#define DM_MOTOR_CAN_ID       0x05U
#define DM_MOTOR_MASTER_ID    0x15U

/*
 * P、V、T 分别是 Position（位置）Velocity（速度rad/s） Torque（扭矩）
 */
/*
 * P、V、T 分别是 Position（位置 rad）Velocity（速度 rad/s） Torque（扭矩 N·m）。
 * 这三个是“有符号”对称范围：MIN = -MAX。
 * 注意：PMAX/VMAX/TMAX 是电机内部“控制幅值”参数（见手册 p25），
 *       必须与调试助手读出的值一致，否则 FloatToUint 映射错位，电机会猛冲。
 *       这里为了防止边界回绕，V_MAX把电机的和软件的值都改大了，用软件做真实输出限幅
 */
#define DM_MOTOR_P_MAX        3.14159F
#define DM_MOTOR_P_MIN       (-DM_MOTOR_P_MAX)
#define DM_MOTOR_V_MAX       30.0F
#define DM_MOTOR_V_MIN       (-DM_MOTOR_V_MAX)
#define DM_MOTOR_T_MAX       11.0F
#define DM_MOTOR_T_MIN       (-DM_MOTOR_T_MAX)


/*
 * Kp、Kd 是 MIT 力矩环增益（见手册 p13）。
 * 它们是“无符号”范围：最小为 0，不取负值。
 */
#define DM_MOTOR_KP_MAX      500.0F
#define DM_MOTOR_KP_MIN      0.0F
#define DM_MOTOR_KD_MAX      5.0F
#define DM_MOTOR_KD_MIN      0.0F


/**
 * @brief 达妙电机反馈数据。
 *
 * 该结构体保存已经完成协议解析的物理量，
 * 供主循环、串口显示和后续PID模块使用。
 */
typedef struct
{
    /**
     * 反馈帧中的电机ID低4位。
     * 当前电机为0x005，因此应为0x05。
     */
    uint8_t motor_id;

    /**
     * 高4位错误状态：
     * 0=失能，1=使能，8=超压，9=欠压，
     * A=过流，B=MOS过温，C=线圈过温，
     * D=通信丢失，E=过载。
     */
    uint8_t error_code;

    /**
     * 位置，单位为rad。
     */
    float position_rad;

    /**
     * 速度，单位为rad/s。
     */
    float velocity_rad_s;

    /**
     * 扭矩，单位为N·m。
     */
    float torque_nm;

    /**
     * MOS温度，单位为摄氏度。
     */
    float mos_temperature_c;

    /*
     * 电机线圈温度，单位为摄氏度。
     */
    float rotor_temperature_c;

    /*
     * 对应的CAN接收序号。
     * 用于判断该反馈是否为新数据。
     */
    uint32_t sequence;
} DmMotor_Feedback;

/**
 * @brief 解析一帧达妙电机反馈。
 *
 * @param frame    CanBus模块提供的原始CAN帧。
 * @param feedback 用于保存解析结果的结构体。
 *
 * @return true表示帧ID正确且解析成功；
 *         false表示参数无效或不是本电机反馈帧。
 */
bool DmMotor_ParseFeedback(
    const CanBus_RxFrame *frame,
    DmMotor_Feedback *feedback);

/*
 * @brief 发送达妙电机使能命令。
 *
 * 电机上电后默认失能，收到使能帧后才接受后续 MIT 控制命令。
 *
 * @param hfdcan 与电机相连的 FDCAN 外设句柄。
 * @return HAL_OK 表示命令成功进入发送 FIFO，其他值表示发送失败。
 */
HAL_StatusTypeDef DmMotor_Enable(FDCAN_HandleTypeDef *hfdcan);

/**
 * @brief 发送达妙电机失能命令。
 *
 * 程序正常退出控制、发生应用层故障或修改参数前，应优先失能电机。
 *
 * @param hfdcan 与电机相连的 FDCAN 外设句柄。
 * @return HAL_OK 表示命令成功进入发送 FIFO，其他值表示发送失败。
 */
HAL_StatusTypeDef DmMotor_Disable(FDCAN_HandleTypeDef *hfdcan);

/*
 * @brief 使用 MIT 模式控制电机速度。
 */
HAL_StatusTypeDef DmMotor_SendMit(
    FDCAN_HandleTypeDef *hfdcan,
    float target_velocity,
    float velocity_kd,
    float target_torque);


#endif /* J4340_MYFIRSTTRY_DM_MOTOR_H */

