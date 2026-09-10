#ifndef IMU_TYPES_H
#define IMU_TYPES_H

/*
 * 文件名：imu_types.h
 *
 * 文件定位：
 *   IMU 相关的基础数据类型定义。
 *
 * 为什么单独放这个文件：
 *   AxisFloat 和 AxisRaw 会同时被 BSP 层、IMU 服务层、应用层间接使用。
 *   单独抽出来可以避免头文件之间互相包含过深，也让“坐标数据类型”更集中。
 */

#include <stdint.h>

/*
 * 三轴浮点向量。
 *
 * 本工程约定所有传给业务层的数据都使用“头盔安装坐标系”：
 *   X = 右
 *   Y = 上
 *   Z = 后
 *
 * 变量名如果带有 mounted，表示这个值已经被转换到上述安装坐标系。
 * 如果以后 IMU 换了贴装方向，只需要修改坐标映射函数，业务逻辑不用跟着大改。
 */
typedef struct {
  /* x 轴分量。当前头盔安装坐标系中，X 正方向为右。 */
  float x;

  /* y 轴分量。当前头盔安装坐标系中，Y 正方向为上。 */
  float y;

  /* z 轴分量。当前头盔安装坐标系中，Z 正方向为后。 */
  float z;
} AxisFloat;

/*
 * 三轴原始整数向量。
 *
 * LSM6DSO 每个轴输出一个 int16_t 原始码值，底层驱动先拆成 AxisRaw，
 * 再乘以灵敏度系数转换成 g 或 dps。
 */
typedef struct {
  /* x 轴原始码值，来自 LSM6DSO 的两个寄存器拼接结果。 */
  int16_t x;

  /* y 轴原始码值，来自 LSM6DSO 的两个寄存器拼接结果。 */
  int16_t y;

  /* z 轴原始码值，来自 LSM6DSO 的两个寄存器拼接结果。 */
  int16_t z;
} AxisRaw;

#endif /* IMU_TYPES_H */
