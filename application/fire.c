//
// Created by ASUS on 2026/12/2.
//

#include "fire.h"
#include "global_data.h"

float shoot_speed_rpm = 6000.0f; // 参考Infantry__demo摩擦轮转速

void fire(void)
{
    if (global_data.gimbal_data.shoot_mode == 1U)
    {
        global_data.gimbal_data.shooter_speed_rpm = shoot_speed_rpm;
    }
    else
    {
        global_data.gimbal_data.shooter_speed_rpm = 0.0f;
    }
}