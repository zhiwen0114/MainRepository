#ifndef LINE_FOLLOW_PROFILES_H
#define LINE_FOLLOW_PROFILES_H

#include "line_follow_controller.h"

/* 获取第二题已通过实车验证的整圈循迹参数。 */
const LineFollowController_Init_Config_s *LineFollowProfiles_GetQuestion2(void);

/* 获取平衡相关题目的低速配置，转向响应与第二题保持一致。 */
const LineFollowController_Init_Config_s *LineFollowProfiles_GetBalance(void);

#endif
