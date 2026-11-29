#pragma once

#include <fsr.h>
#include <imu.h>
#include <joints.h>

struct LolaSensorFrame
{
    Joints joints;
    IMU imu;
    FSR fsr;
};
