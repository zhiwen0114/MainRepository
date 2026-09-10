#include "line_follow_course.h"

#include <assert.h>
#include <stdio.h>

/**
 * @brief 验证起点横线、正常循迹和终点锁定的完整状态转换
 */
static void test_start_line_and_finish_latch(void) {
  LineFollowCourse instance;

  LineFollowCourse_Start(&instance);

  /* 起点处4灯及以上都属于横线，应直行离开而不是立即停车。 */
  assert(LineFollowCourse_Update(&instance, 4U, true) ==
         LINE_FOLLOW_COURSE_ACTION_DEPART_STRAIGHT);
  assert(LineFollowCourse_Update(&instance, 7U, true) ==
         LINE_FOLLOW_COURSE_ACTION_DEPART_STRAIGHT);
  assert(LineFollowCourse_Update(&instance, 8U, false) ==
         LINE_FOLLOW_COURSE_ACTION_DEPART_STRAIGHT);

  /* 3灯仍属于普通线路，取得有效位置后转入正常循迹。 */
  assert(LineFollowCourse_Update(&instance, 3U, true) ==
         LINE_FOLLOW_COURSE_ACTION_FOLLOW);

  /* 正常循迹后再次达到4灯即表示终点，必须立即锁定停车。 */
  assert(LineFollowCourse_Update(&instance, 4U, true) ==
         LINE_FOLLOW_COURSE_ACTION_STOP);
  assert(LineFollowCourse_IsFinished(&instance));

  /* 终点之后即使传感器重新看到普通黑线，也禁止自动恢复运行。 */
  assert(LineFollowCourse_Update(&instance, 1U, true) ==
         LINE_FOLLOW_COURSE_ACTION_STOP);

  /* 再次按键启动会清除上一圈终点锁定，允许开始新一圈。 */
  LineFollowCourse_Start(&instance);
  assert(!LineFollowCourse_IsFinished(&instance));
  assert(LineFollowCourse_Update(&instance, 8U, false) ==
         LINE_FOLLOW_COURSE_ACTION_DEPART_STRAIGHT);
}

/**
 * @brief 验证丢线或通信异常不会被误认为起点横线
 */
static void test_invalid_line_stops(void) {
  LineFollowCourse instance;

  LineFollowCourse_Start(&instance);
  assert(LineFollowCourse_Update(&instance, 0U, false) ==
         LINE_FOLLOW_COURSE_ACTION_STOP);
  assert(!LineFollowCourse_IsFinished(&instance));
}

int main(void) {
  test_start_line_and_finish_latch();
  test_invalid_line_stops();
  puts("line follow course: all tests passed");
  return 0;
}
