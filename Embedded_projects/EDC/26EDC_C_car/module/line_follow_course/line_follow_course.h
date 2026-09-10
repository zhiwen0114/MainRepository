/**
 ******************************************************************************
 * @file    line_follow_course.h
 * @author  Xun Wei
 * @brief   单圈循迹起终点状态管理接口声明
 * @note    本模块只区分起点横线、普通线路和终点横线，不访问传感器或电机。
 ******************************************************************************
 */

#ifndef LINE_FOLLOW_COURSE_H
#define LINE_FOLLOW_COURSE_H

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief 状态管理输出给循迹应用的动作
 */
typedef enum {
  LINE_FOLLOW_COURSE_ACTION_STOP = 0U,       /**< 立即停车并保持当前状态 */
  LINE_FOLLOW_COURSE_ACTION_DEPART_STRAIGHT, /**< 按居中误差直行离开起点 */
  LINE_FOLLOW_COURSE_ACTION_FOLLOW           /**< 使用传感器位置正常循迹 */
} LineFollowCourse_Action_e;

/**
 * @brief 单圈循迹运行实例
 */
typedef struct {
  uint8_t has_left_start; /**< 0表示尚未见到普通线路，非0表示已经离开起点横线 */
  uint8_t finished;       /**< 0表示本圈未完成，非0表示终点停车已经锁定 */
} LineFollowCourse;

/**
 * @brief 开始新一圈并清除上一次终点锁定
 * @param instance 调用者持有的运行实例，不允许为空
 * @note 应在用户明确按键启动时调用，普通丢线或停车不得自动清除终点锁定。
 */
void LineFollowCourse_Start(LineFollowCourse *instance);

/**
 * @brief 根据有效探头数量和位置有效性决定本周期循迹动作
 * @param instance 已开始运行的实例，不允许为空
 * @param activeCount 当前检测到黑线的探头数量，范围0..8
 * @param lineValid true表示当前位图可以计算普通循迹位置
 * @return 本周期应执行的停车、直行离开起点或正常循迹动作
 * @note activeCount大于等于6时优先判为横线，不再作为普通弯道处理。
 */
LineFollowCourse_Action_e LineFollowCourse_Update(
    LineFollowCourse *instance,
    uint8_t activeCount,
    bool lineValid);

/**
 * @brief 查询终点停车是否已经锁定
 * @param instance 运行实例指针，允许为空
 * @retval true 已经在本圈正常循迹后再次检测到横线
 * @retval false 尚未完成，或者instance为空
 */
bool LineFollowCourse_IsFinished(const LineFollowCourse *instance);

#endif
