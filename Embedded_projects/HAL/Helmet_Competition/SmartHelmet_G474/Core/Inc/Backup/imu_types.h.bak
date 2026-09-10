#ifndef IMU_TYPES_H
#define IMU_TYPES_H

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
  float x;
  float y;
  float z;
} AxisFloat;

/*
 * 三轴原始整数向量。
 *
 * LSM6DSO 每个轴输出一个 int16_t 原始码值，底层驱动先拆成 AxisRaw，
 * 再乘以灵敏度系数转换成 g 或 dps。
 */
typedef struct {
  int16_t x;
  int16_t y;
  int16_t z;
} AxisRaw;

#endif /* IMU_TYPES_H */
