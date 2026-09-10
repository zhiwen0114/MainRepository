#ifndef IMU_SERVICE_H
#define IMU_SERVICE_H

/*
 * IMU 服务层。
 *
 * 它位于底层 LSM6DSO 驱动和头盔业务逻辑之间：
 *   bsp_lsm6dso.c -> 负责读寄存器，输出原始物理量
 *   imu_service.c -> 负责坐标映射、角度计算、陀螺仪零偏处理
 *   helmet_app.c  -> 负责转向灯、姿态不正、跌倒灯等业务状态
 */

#include "bsp_lsm6dso.h"
#include "imu_types.h"
#include <stdbool.h>
#include <stdint.h>

/* 主循环 IMU 更新周期。20ms 对应 50Hz，适合当前串口调试和动作判断。 */
#define IMU_SAMPLE_PERIOD_MS         20U

/*
 * 业务层使用的姿态数据。
 *
 * acc_mounted_g      : 安装坐标系下的加速度，单位 g
 * gyro_mounted_dps   : 安装坐标系下的角速度，单位 dps
 * pitch_fwd_deg      : 前后俯仰角，低头/仰头使用
 * roll_right_deg     : 左右歪头角，目前主要用于调试观察
 * yaw_rate_dps       : 绕 Y 轴的水平扭头角速度，已经扣除零偏
 * temp_c             : 芯片温度
 */
typedef struct {
  AxisFloat acc_mounted_g;
  AxisFloat gyro_mounted_dps;
  float pitch_fwd_deg;
  float roll_right_deg;
  float yaw_rate_dps;
  float temp_c;
} ImuPose;

/* 清空滤波状态和陀螺仪零偏。 */
void ImuService_Reset(void);

/*
 * 上电后保持静止，采样若干次 gyro Y，计算水平扭头轴的零偏。
 *
 * sample_count : 采样次数
 * delay_ms     : 每次采样间隔
 * bias_dps     : 可选输出，得到的零偏值
 */
bool ImuService_CalibrateGyroY(uint32_t sample_count, uint32_t delay_ms, float *bias_dps);

/* 输入一帧 LSM6DSO 数据，输出业务层可直接使用的姿态数据。 */
void ImuService_Update(const Lsm6dsoSample *sample, uint32_t elapsed_ms, ImuPose *pose);

#endif /* IMU_SERVICE_H */
