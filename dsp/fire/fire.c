//
// Created by ASUS on 2026/12/2.
//

#include "fire.h"

#include "../../application/global_data.h"
#include "../../device/motor/motor.h"

float fire_speed_rpm = 1500.0f; // 每秒一转

void fire(void)
{
    struct motor_device *motor = motor_get_device("MG4005E_STIR");
    float speed = 0.0f;

    if (global_data.fire == 1U)
    {
        speed = fire_speed_rpm * 6.0f; // rpm转为驱动接口的度/秒
    }
    else if (global_data.fire == 2U)
    {
        speed = -fire_speed_rpm * 0.1f * 6.0f;
    }
    motor->set_target(motor, 1, speed);
}