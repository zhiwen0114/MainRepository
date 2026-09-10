//
// Created by YZW on 2026/7/24.
//

    uint32_t now_tick = HAL_GetTick();

    /*
     * === PID 控制块：由 TIM7 中断置位触发 ===
     * 每次检测到 flag，说明距上次执行恰好 1ms。
     * dt 固定为 0.001s，比用 HAL_GetTick 差值更精确。
     */
    if (pid_update_flag)
    {
      pid_update_flag = false;  /* 先清标志，再做计算 */

      /*
       * 第一步：读取最新 CAN 反馈。
       * 如果有新帧(sequence变化)，解析出位置、速度、扭矩。
       */
      if (CanBus_ReadLatestFrame(&latest_can_frame))
      {
        if (latest_can_frame.sequence != last_feedback_sequence)
        {
          last_feedback_sequence = latest_can_frame.sequence;

          if (DmMotor_ParseFeedback(&latest_can_frame, &motor_feedback))
          {
            motor_feedback_valid = true;
          }
        }
      }

      /*
       * 第二步：只有反馈有效才执行串级 PID。
       * 如果还没收到反馈就计算，PID 会基于零值算出错误输出。
       */
      if (motor_feedback_valid)
      {
        float dt = 0.001F;  /* TIM7 周期固定 1ms */

        /*
         * 外环：位置环 PD
         *   设定值 = target_position
         *   测量值 = motor_feedback.position_rad
         *   输出   = 目标速度（已限幅到 V_MAX）
         */
        float target_velocity_cmd = PID_Calculate(
            &position_pid,
            target_position,
            motor_feedback.position_rad,
            dt);

        /*
         * 内环：速度环 PI
         *   设定值 = 外环输出的目标速度
         *   测量值 = motor_feedback.velocity_rad_s
         *   输出   = 扭矩（已限幅到 T_MAX）
         */
        float torque_cmd = PID_Calculate(
            &velocity_pid,
            target_velocity_cmd,
            motor_feedback.velocity_rad_s,
            dt);

        /*
         * 第三步：发送纯扭矩命令。
         * kp=0, kd=0, p=0, v=0，只填 torque，完全旁路电机内置 PID。
         */
        if (DmMotor_SendMit(
                &hfdcan1,
                0.0F,         /* v_des = 0 */
                0.0F,         /* kd = 0 */
                torque_cmd) != HAL_OK)
        {
          /*
           * CAN发送失败时退出本次闭环控制并清除PID历史状态。
           * 不关闭全局中断，便于通信恢复和继续观察系统状态。
           */
          motor_feedback_valid = false;
          last_torque_cmd = 0.0F;
          PID_Reset(&position_pid);
          PID_Reset(&velocity_pid);
        }

        /*
         * 保存中间量，供 VOFA 遥测使用。
         */
        last_target_velocity = target_velocity_cmd;
        last_torque_cmd = torque_cmd;
      }
    }

    /*
     * === VOFA 遥测块：独立计时，不影响 PID 节拍 ===
     * 保持原来的 20ms 节奏，用 HAL_GetTick 计时。
     */
    if (motor_feedback_valid && ((now_tick - last_telemetry_tick) >= 20U)){
      last_telemetry_tick = now_tick;

      vofa_channels[0] = target_position;
      vofa_channels[1] = motor_feedback.position_rad;
      vofa_channels[2] = last_target_velocity;
      vofa_channels[3] = motor_feedback.velocity_rad_s;
      vofa_channels[4] = last_torque_cmd;

      /* VOFA只是遥测输出，发送失败不能中止主控制流程。 */
      (void)VofaJustFloat_Send(
              &huart2,
              vofa_channels,
              5U);
    }
