/**
 ******************************************************************************
 * @file    line_follow_course.c
 * @author  Xun Wei
 * @brief   单圈循迹起终点状态管理实现
 ******************************************************************************
 */

#include "line_follow_course.h"

#include <stddef.h>

/** @brief 判定横线所需的最少有效探头数量 */
#define LINE_FOLLOW_COURSE_CROSS_LINE_MIN_SENSORS (4U)

void LineFollowCourse_Start(LineFollowCourse *instance) {
  if (instance == NULL) {
    return;
  }

  instance->has_left_start = 0U;
  instance->finished = 0U;
}

LineFollowCourse_Action_e LineFollowCourse_Update(
    LineFollowCourse *instance,
    uint8_t activeCount,
    bool lineValid) {
  if ((instance == NULL) || (instance->finished != 0U)) {
    return LINE_FOLLOW_COURSE_ACTION_STOP;
  }

  if (activeCount >= LINE_FOLLOW_COURSE_CROSS_LINE_MIN_SENSORS) {
    if (instance->has_left_start == 0U) {
      /* 首次横线位于车体下方，使用零误差直行驶离。 */
      return LINE_FOLLOW_COURSE_ACTION_DEPART_STRAIGHT;
    }

    /* 只有见过普通赛道后，再次达到4灯才是本圈终点。 */
    instance->finished = 1U;
    return LINE_FOLLOW_COURSE_ACTION_STOP;
  }

  if (lineValid) {
    instance->has_left_start = 1U;
    return LINE_FOLLOW_COURSE_ACTION_FOLLOW;
  }

  return LINE_FOLLOW_COURSE_ACTION_STOP;
}

bool LineFollowCourse_IsFinished(const LineFollowCourse *instance) {
  return (instance != NULL) && (instance->finished != 0U);
}
