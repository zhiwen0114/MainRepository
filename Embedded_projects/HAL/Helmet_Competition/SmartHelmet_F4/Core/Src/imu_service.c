/*
 * 文件名：imu_service.c
 *
 * 文件定位：
 *   这是 IMU 服务层，不是 LSM6DSO 寄存器驱动层，也不是头盔业务应用层。
 *
 * 它的输入：
 *   Lsm6dsoSample，即 bsp_lsm6dso.c 读出来的一帧加速度、陀螺仪和温度。
 *
 * 它的输出：
 *   ImuPose，即 helmet_app.c 可以直接使用的姿态数据。
 *
 * 这一层不碰寄存器，只负责把 LSM6DSO 输出整理成“业务能直接用”的姿态量。
 *
 * 核心思想：
 *   1. 先把芯片原始坐标映射到头盔安装坐标系
 *   2. 用加速度估算前后俯仰角
 *   3. 用陀螺仪 Y 轴估算水平扭头速度
 *   4. 对陀螺仪零偏做一次上电校准，并在静止时缓慢修正
 *
 * 当前实际安装坐标系：
 *   X = 右
 *   Y = 上
 *   Z = 后
 *
 * 这个坐标系非常关键：
 *   - 水平转头本质是绕“竖直轴”旋转，所以使用 Y 轴陀螺仪。
 *   - 前后低头/仰头主要体现在 Y/Z 平面内，所以 pitch 使用 Y、Z 加速度计算。
 *   - 左右歪头主要体现在 X/Y 平面内，所以 roll 使用 X、Y 加速度计算。
 *
 * 变量命名约定：
 *   - raw_ 前缀：还没有扣除零偏或滤波前的原始测量量。
 *   - filtered_ 前缀：经过一阶低通滤波后的量。
 *   - bias 后缀：静止零偏估计值。
 *   - mounted：已经转换到头盔安装坐标系。
 */

#include "imu_service.h"

#include <math.h>

/* 弧度转角度系数：角度 = 弧度 * 180 / pi。 */
#define RAD_TO_DEG                   57.2957795f

/* 小于这个角速度时直接视作 0，避免串口输出和状态机被噪声抖动。 */
#define YAW_RATE_DEADBAND_DPS        2.0f

/*
 * 判断“可能静止”的角速度门限。
 *
 * raw_gyro_y_dps 和 gyro_y_bias_dps 的差值小于这个值时，
 * 认为当前没有明显水平扭头动作，可以谨慎地修正零偏。
 */
#define YAW_STILL_RAW_LIMIT_DPS      6.0f

/*
 * 零偏自适应步长。
 *
 * 数值越小：
 *   - 零偏变化越慢
 *   - 更不容易把真实转头动作误当成零偏
 *
 * 数值越大：
 *   - 温漂修正更快
 *   - 但动作慢时可能把有效角速度吃掉
 */
#define YAW_BIAS_ADAPT_ALPHA         0.01f

/*
 * gyro_y_bias_dps 是 gyro Y 轴零偏估计。
 *
 * 理想状态下，头盔完全静止时 gyro Y 应该为 0 dps。
 * 但真实 MEMS 陀螺仪会有静止偏置，例如 +0.8 dps 或 -1.5 dps。
 * 如果不减掉这个偏置，yaw_angle_deg 会持续积分漂移。
 */
static float gyro_y_bias_dps = 0.0f;

/*
 * filtered_gyro_y_dps 是 gyro Y 的一阶低通滤波结果。
 *
 * 一阶低通公式：
 *   filtered = 0.8 * filtered_old + 0.2 * raw
 *
 * 作用：
 *   - 降低单次采样尖峰噪声。
 *   - 让 yaw_rate_dps 更平滑。
 *
 * 代价：
 *   - 会引入一点点延迟。
 */
static float filtered_gyro_y_dps = 0.0f;

/*
 * 坐标映射函数。
 *
 * 参数说明：
 *   sensor  : BSP 层读出来的三轴量。
 *   mounted : 转换后的头盔安装坐标系三轴量。
 *
 * 当前你的 IMU 实际安装方向已经约定成：
 *   X = 右
 *   Y = 上
 *   Z = 后
 *
 * 这里目前是直接透传，因为底层采样已经按这个坐标解释。
 * 如果后面你改了贴装方向，只需要在这里改映射，不用重写业务逻辑。
 */
static void ApplyMountTransform(const AxisFloat *sensor, AxisFloat *mounted)
{
  /*
   * 当前版本直接透传，不做符号翻转和轴交换。
   *
   * 如果后续实际测试发现某个轴方向反了，可以在这里集中修改，例如：
   *   mounted->x = -sensor->x;
   * 或者如果 X/Y 贴反，可以做轴交换：
   *   mounted->x = sensor->y;
   *   mounted->y = sensor->x;
   */
  mounted->x = sensor->x;
  mounted->y = sensor->y;
  mounted->z = sensor->z;
}

/*
 * 清空 IMU 服务层内部状态。
 *
 * 这会清掉：
 *   - gyro Y 零偏估计
 *   - gyro Y 滤波历史
 *
 * 注意：
 *   它不会操作 LSM6DSO 硬件寄存器。
 */
void ImuService_Reset(void)
{
  gyro_y_bias_dps = 0.0f;
  filtered_gyro_y_dps = 0.0f;
}

/*
 * 校准水平扭头轴的陀螺仪零偏。
 *
 * 参数说明：
 *   sample_count : 采样次数。越大越稳，但开机等待越久。
 *   delay_ms     : 两次采样之间的延时，单位 ms。
 *   bias_dps     : 输出参数，可为 NULL。非 NULL 时返回计算出的零偏。
 *
 * 使用前提：
 *   调用这个函数时，头盔必须保持静止。
 *   如果校准时头盔正在转动，gyro_y_bias_dps 会被算错，后续转头角会明显漂移。
 *
 * 返回值：
 *   true  : 所有采样均成功，零偏计算完成。
 *   false : 某次 LSM6DSO_ReadSample() 失败，校准失败。
 */
bool ImuService_CalibrateGyroY(uint32_t sample_count, uint32_t delay_ms, float *bias_dps)
{
  float sum = 0.0f;

  ImuService_Reset();

  for (uint32_t i = 0; i < sample_count; i++)
  {
    Lsm6dsoSample sample;
    AxisFloat gyro_mounted;

    if (!LSM6DSO_ReadSample(&sample))
    {
      return false;
    }

    ApplyMountTransform(&sample.gyro_dps, &gyro_mounted);

    /*
     * 只累加 mounted.y：
     *   当前头盔坐标中 Y 是竖直轴，水平扭头绕 Y 旋转。
     *   因此 yaw_rate_dps 来自 gyro_mounted.y。
     */
    sum += gyro_mounted.y;

    /*
     * 这里使用 HAL_Delay 是因为校准只在初始化阶段执行一次。
     * 后期迁移 FreeRTOS 时，可以改成 osDelay(delay_ms)，避免阻塞调度器。
     */
    HAL_Delay(delay_ms);
  }

  gyro_y_bias_dps = sum / (float)sample_count;
  filtered_gyro_y_dps = gyro_y_bias_dps;

  if (bias_dps != NULL)
  {
    *bias_dps = gyro_y_bias_dps;
  }

  return true;
}

/*
 * 更新一帧 IMU 姿态输出。
 *
 * 参数说明：
 *   sample     : BSP 层输出的一帧传感器物理量。
 *   elapsed_ms : 距离上次更新经过的时间，单位 ms。
 *                当前函数没有直接积分角度，因此暂未使用，保留给后续滤波器扩展。
 *   pose       : 输出参数，写入业务层需要的姿态量。
 *
 * 重要说明：
 *   - pitch_fwd_deg 和 roll_right_deg 主要由加速度计算，静止时不会长期漂移。
 *   - yaw_rate_dps 来自陀螺仪，只是“角速度”，不是绝对 yaw 角。
 *   - 真正的 yaw_angle_deg 积分在 helmet_app.c 中完成。
 */
void ImuService_Update(const Lsm6dsoSample *sample, uint32_t elapsed_ms, ImuPose *pose)
{
  float raw_gyro_y_dps;
  float yaw_rate_dps;
  bool yaw_still;

  /*
   * elapsed_ms 当前没有参与计算。
   * 加这一句是为了明确告诉编译器“这是有意未使用”，避免 warning。
   */
  (void)elapsed_ms;

  /*
   * 第一步：坐标转换。
   *
   * 后续所有姿态算法都只使用 mounted 坐标，不再直接使用 sensor 坐标。
   * 这能保证贴装方向变化时，修改点集中在 ApplyMountTransform()。
   */
  ApplyMountTransform(&sample->acc_g, &pose->acc_mounted_g);
  ApplyMountTransform(&sample->gyro_dps, &pose->gyro_mounted_dps);

  /*
   * 前后俯仰角 pitch_fwd_deg：
   *   用加速度方向估算重力方向，从而得到前后倾角。
   *   当前安装坐标下，Y 是上、Z 是后，因此这里用 Y/Z 组合来估算前后俯仰。
   */
  pose->pitch_fwd_deg = atan2f(-pose->acc_mounted_g.z, pose->acc_mounted_g.y) * RAD_TO_DEG;

  /*
   * 左右滚转角 roll_right_deg：
   *   这主要用于串口观察和调试坐标是否正确。
   */
  pose->roll_right_deg = atan2f(pose->acc_mounted_g.x, pose->acc_mounted_g.y) * RAD_TO_DEG;

  /*
   * 用 gyro Y 作为水平扭头角速度。
   * 先低通，再减零偏，最后加一个死区。
   */
  raw_gyro_y_dps = pose->gyro_mounted_dps.y;

  /*
   * 一阶低通滤波：
   *   80% 保留上一时刻，20% 使用新采样。
   * 这是一个非常轻量的滤波方式，适合 STM32F407 裸机验证阶段。
   */
  filtered_gyro_y_dps = 0.8f * filtered_gyro_y_dps + 0.2f * raw_gyro_y_dps;

  /*
   * 扣除零偏后，才是给业务层使用的水平扭头角速度。
   */
  yaw_rate_dps = filtered_gyro_y_dps - gyro_y_bias_dps;

  /*
   * 只有当动作非常接近静止时，才允许零偏缓慢自适应。
   * 这样能压住长期温漂，但不会在扭头动作过程中把有效信号吃掉。
   */
  yaw_still = fabsf(raw_gyro_y_dps - gyro_y_bias_dps) < YAW_STILL_RAW_LIMIT_DPS;
  if (yaw_still)
  {
    gyro_y_bias_dps = (1.0f - YAW_BIAS_ADAPT_ALPHA) * gyro_y_bias_dps +
                      YAW_BIAS_ADAPT_ALPHA * filtered_gyro_y_dps;
    yaw_rate_dps = filtered_gyro_y_dps - gyro_y_bias_dps;
  }

  if (fabsf(yaw_rate_dps) < YAW_RATE_DEADBAND_DPS)
  {
    yaw_rate_dps = 0.0f;
  }

  pose->yaw_rate_dps = yaw_rate_dps;
  pose->temp_c = sample->temp_c;
}
