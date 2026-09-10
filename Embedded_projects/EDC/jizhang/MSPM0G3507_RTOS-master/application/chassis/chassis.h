//
// Created by XunWei on 2026/7/26.
//

#ifndef MSPM0G3507_FIRMWARE_CHASSIS_H
#define MSPM0G3507_FIRMWARE_CHASSIS_H

#include "controller.h"
#include "daemon.h"

typedef struct
{
    PIDInstance angle_pid;
    PIDInstance speed_pid;
} AttitudeController;

typedef struct
{
    PIDInstance trance_pid;
} TranceController;

typedef struct
{
    PIDInstance vision_pid;
} VisionController;

typedef struct
{
    AttitudeController AttitudeController;
    VisionController VisionController;
    TranceController TranceController;
    DaemonInstance chassis_daemon;

} ChassisInstance;

#endif // MSPM0G3507_FIRMWARE_CHASSIS_H
