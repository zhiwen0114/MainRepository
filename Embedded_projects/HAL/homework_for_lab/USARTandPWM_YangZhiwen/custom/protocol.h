//
// Created by YZW on 2026/2/10.
//

#ifndef HOMEWORK_3_PROTOCOL_H
#define HOMEWORK_3_PROTOCOL_H

#include <stdint.h>

typedef struct Led1Cmd
{
    uint8_t is_light; // LED使能 对2取余结果为1则灯亮，结果为0则灯灭
    uint8_t verify; // 校验位，等于对is_light按位取反
} Led1Cmd;

/*
 * 校验位为 id 与 light 的低二位之和
 */
typedef struct
{
    struct
    {
        uint8_t id : 2;
        uint8_t light : 6;
    } light_cmd;
    uint8_t verify;

} LightCmd;  //包头为0xAD
/*
 * 校验位为 id 与 speed 的低二位之和
 */
typedef struct
{
    struct
    {
        uint8_t id : 2;
        uint8_t speed : 6;
    } speed_cmd;
    uint8_t verify;
} Speedcmd;  // 0xAE
/*
 * 校验位为 light 的低四位和 speed 的低四位按照uint8_t的位域所组合成的一字节数据，
 speed 的低四位为这个字节的高四位
 */
typedef struct
{
    struct
    {
        uint8_t id : 2;
        uint8_t light : 7;
        uint8_t speed : 7;
    } led_cmd;
    uint8_t verify;
} LEDcmd;  // 0xAF

#endif //HOMEWORK_3_PROTOCOL_H