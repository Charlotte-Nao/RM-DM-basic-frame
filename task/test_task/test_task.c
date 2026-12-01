/**
* @file test_task.c
 * @brief just test
 */

#include "test_task.h"

#include "cmsis_os2.h"
#include "../../application/global_data.h"
#include "../../application/motor.h"
#include "../../application/move.h"
#include "../../application/mode.h"
#include "../../application/fire.h"
#include "../../bus/can/can_send.h"

void test_task(void)
{
    osDelay(1000U);
    while (global_data.imu_data.imu_ready == 0U)
    {
        osDelay(1U);
    }
    shooter_enable();

    for (;;) {
        if (global_data.imu_data.imu_ready != 0U)
        {
            mode_control();
            gimbal_send();
            fire();
            move();
        }

        osDelay(1);
    }
}
