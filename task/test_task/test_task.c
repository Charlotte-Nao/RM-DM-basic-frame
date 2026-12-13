/**
* @file test_task.c
 * @brief just test
 */

#include "test_task.h"

#include <string.h>

#include "cmsis_os2.h"
#include "../../device/motor/motor.h"
#include "../../dsp/math.h"
#include "../../application/global_data.h"
#include "../../application/mode/mode_control.h"
#include "../../bsp/LED/LED.h"
#include "../../bsp/pwm/pwm.h"
#include "../../bsp/usb/usb.h"
#include "../../dsp/big_jump/big_jump.h"
#include "../../dsp/LinkageSolution/linkage_solution.h"
#include "../../dsp/LegLength/leg_length.h"
#include "../../dsp/State/state.h"
#include "../../dsp/LQR/lqr.h"
#include "../../dsp/ComprensiveControl/comprensive_control.h"
#include "../../dsp/FnSolve/fn_solve.h"
#include "../../dsp/big_jump/big_jump.h"
#include "../../dsp/climb/climb.h"
#include "../../dsp/CRClimb/CR_climb.h"
#include "../../dsp/self_save/self_save.h"
#include "../../dsp/TraceTracking/trace_tracking.h"
#include "../../dsp/Gimbal/gimbal.h"
#include "../../dsp/fire/fire.h"

void test_task(void)
{
    osDelay(1000U);

    for (;;) {
        mode_control();
        vmc_calculate();
        leg_pd();
        state_update();
        fn_solve();
        self_save();
        if (global_data.save_stage == 1U)
        {
            jump_air();
            if (global_data.climb_stage == 0U || global_data.climb_stage == 1U || global_data.save_stage == 1U)
            {
                trace_tracking_calculate();
            }

            if (global_data.jump_stage != 3U && global_data.jump_stage != 4U)
            {
                equalize_phi0();
                // equalize_roll();
                if (global_data.spining_mode == 1U)
                {
                    spinning_top();
                }
                else
                {
                    chassis_chase();
                }
            }
            climb();
            // collision_test();
        }

        // 位控接口
        // if (global_data.save_stage == 1U && global_data.climb_stage >= 2U && global_data.climb_stage <= 4U)
        // {
        //     CRclimb();
        //     pos_send();
        // }
        // else
        // {
        //     torque_send ();
        // }

        torque_send ();

        gimbal_select();
        fire();

        osDelay(1);
    }

}