//
// Created by YZW on 2026/7/28.
//

// if ((now_tick - last_telemetry_tick) >= 20U)
// {
//     last_telemetry_tick = now_tick;
//     dr16_online = DR16_Read(&dr16_data);
//
//     /*
//      * 摇杆减去中位值后，VOFA中应显示约-660至+660。
//      * 摇杆居中时应接近0。
//      */
//     vofa_channels[0] =
//         (float)((int32_t)dr16_data.channel[0] - (int32_t)DR16_CHANNEL_RAW_MID);
//     vofa_channels[1] =
//         (float)((int32_t)dr16_data.channel[1] - (int32_t)DR16_CHANNEL_RAW_MID);
//     vofa_channels[2] =
//         (float)((int32_t)dr16_data.channel[2] - (int32_t)DR16_CHANNEL_RAW_MID);
//     vofa_channels[3] =
//         (float)((int32_t)dr16_data.channel[3] - (int32_t)DR16_CHANNEL_RAW_MID);
//
//     /*
//      * 用十位和个位同时显示左右开关。
//      * 例如13表示左开关为1、右开关为3。
//      */
//     vofa_channels[4] =
//         (float)((uint32_t)dr16_data.switch_left * 10U +
//                 (uint32_t)dr16_data.switch_right);
//
//     vofa_channels[5] = (float)dr16_data.valid_frame_count;
//     vofa_channels[6] = (float)dr16_data.invalid_frame_count;
//     vofa_channels[7] = dr16_online ? 1.0F : 0.0F;
//
//     if (VofaJustFloat_Send(
//             &huart2,
//             vofa_channels,
//             8U) != HAL_OK)
//     {
//         vofa_tx_error_count++;
//     }
// }