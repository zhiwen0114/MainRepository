//
// Created by YZW on 2026/2/10.
//

#ifndef HOMEWORK_3_VERIFY_H
#define HOMEWORK_3_VERIFY_H

#include  "protocol.h"

uint8_t verify_light(const LightCmd* cmd);
uint8_t verify_speed(const Speedcmd* cmd);
uint8_t verify_led(const LEDcmd* cmd);
uint8_t calcVerify(const Led1Cmd* const pack);

#endif //HOMEWORK_3_VERIFY_H