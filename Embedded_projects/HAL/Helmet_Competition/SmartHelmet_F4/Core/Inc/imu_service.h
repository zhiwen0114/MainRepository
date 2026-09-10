#ifndef IMU_SERVICE_H
#define IMU_SERVICE_H

/*
 * 文件名：imu_service.h
 *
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

/*
 * 主循环 IMU 更新周期。
 *
 * 当前值 20ms 对应 50Hz。
 * 注意：当前 helmet_app.c 实际由 10ms TIM tick 驱动，
 * 这个宏保留给后续如果需要固定 IMU 采样任务周期时使用。
 */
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
  /*
   * acc_mounted_g:
   *   已转换到头盔安装坐标系的加速度。
   *   单位是 g。
   *   静止时，三轴合加速度模长通常接近 1g。
   */
  AxisFloat acc_mounted_g;

  /*
   * gyro_mounted_dps:
   *   已转换到头盔安装坐标系的角速度。
   *   单位是 dps，即 degree per second。
   */
  AxisFloat gyro_mounted_dps;

  /*
   * pitch_fwd_deg:
   *   前后俯仰角。
   *   当前用于“姿势不正”检测。
   *   绝对值越大，表示低头或仰头越明显。
   */
  float pitch_fwd_deg;

  /*
   * roll_right_deg:
   *   左右歪头角。
   *   当前主要用于串口调试，帮助确认坐标系是否正确。
   */
  float roll_right_deg;

  /*
   * yaw_rate_dps:
   *   水平扭头角速度。
   *   当前安装坐标下，水平扭头绕 Y 轴，所以它来自 gyro_mounted_dps.y。
   *   该值已经做了低通滤波、零偏扣除和小角速度死区处理。
   */
  float yaw_rate_dps;

  /*
   * temp_c:
   *   LSM6DSO 芯片内部温度，单位摄氏度。
   *   当前只用于调试观察，不参与业务判断。
   */
  float temp_c;
} ImuPose;

/*
 * 清空滤波状态和陀螺仪零偏。
 *
 * 典型用途：
 *   - 上电初始化时先清一次。
 *   - 后续如果增加“重新校准 IMU”功能，可以先调用它。
 */
void ImuService_Reset(void);

/*
 * 上电后保持静止，采样若干次 gyro Y，计算水平扭头轴的零偏。
 *
 * sample_count : 采样次数
 * delay_ms     : 每次采样间隔
 * bias_dps     : 可选输出，得到的零偏值
 *
 * 返回值：
 *   true  : 校准成功。
 *   false : 采样过程中读取 LSM6DSO 失败。
 *
 * 重要前提：
 *   校准期间头盔必须保持静止，否则会把真实动作误算进零偏。
 */
bool ImuService_CalibrateGyroY(uint32_t sample_count, uint32_t delay_ms, float *bias_dps);

/*
 * 输入一帧 LSM6DSO 数据，输出业务层可直接使用的姿态数据。
 *
 * sample:
 *   BSP 层读取到的一帧 IMU 数据。
 *
 * elapsed_ms:
 *   与上一帧的时间间隔。当前实现保留该参数，后续扩展互补滤波/卡尔曼滤波时会用到。
 *
 * pose:
 *   输出参数，写入计算后的姿态量。
 */
void ImuService_Update(const Lsm6dsoSample *sample, uint32_t elapsed_ms, ImuPose *pose);

#endif /* IMU_SERVICE_H */
