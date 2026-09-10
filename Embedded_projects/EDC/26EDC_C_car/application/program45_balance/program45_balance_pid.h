#ifndef PROGRAM45_BALANCE_PID_H
#define PROGRAM45_BALANCE_PID_H

#include "ball_balance_controller.h"

/** @brief 获取第四、五题独立的小球中点保持PID参数。 */
const BallBalanceConfig_s *Program45BalancePid_GetConfig(void);

#endif
