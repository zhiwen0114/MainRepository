//
// Created by YZW on 2026/2/10.
//

#include "Verify.h"
#include "stdbool.h"
uint8_t verify_light(const LightCmd* cmd) {
    uint8_t verify = cmd->light_cmd.id + ( (cmd->light_cmd.light) & 0x03);
    if (verify == cmd->verify) return true;
    else return false;
}
uint8_t verify_speed(const Speedcmd* cmd) {
    uint8_t verify = cmd->speed_cmd.id + ( (cmd->speed_cmd.speed) & 0x03);
    if (verify == cmd->verify) return true;
    else return false;
}
uint8_t verify_led(const LEDcmd* cmd) {
    uint8_t verify = (cmd->led_cmd.light & 0x0F) | (cmd->led_cmd.speed & 0x0F)<<4 ;
    if (verify == cmd->verify) return true;
    else return false;
}
uint8_t calcVerify(const Led1Cmd* const pack)  //指针本身和指向都不可改
{
    uint8_t verify = ~pack->is_light;
    if (verify == pack->verify)
    {
        return true;
    }
    return false;
}