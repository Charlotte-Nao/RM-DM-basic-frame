//
// Created by ASUS on 2026/11/29.
//

#include "mode.h"
#include "global_data.h"
#include "motor.h"

void mode_control(void)
{
    switch (global_data.gimbal_data.mode)
    {
    case 0U:
        if (global_data.gimbal_data.pitch_enabled != 0U)
        {
            pitch_disable();
        }
        break;
    case 1U:
        if (global_data.gimbal_data.pitch_enabled == 0U)
        {
            pitch_enable();
        }
        break;
    default:
        break;
    }
}