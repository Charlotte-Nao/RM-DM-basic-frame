//
// Created by ASUS on 2026/11/28.
//

#include "CR_climb.h"
#include "../../application/global_data.h"
#include "../ContrarySolve/contrary_solve.h"
#include <math.h>

void CRclimb(void)
{
    global_data.control_data.T_w_l = 0.0f;
    global_data.control_data.T_w_r = 0.0f;

    if (global_data.climb_stage == 2U)
    {
        // 目标领先实际腿角 0.5rad，到最终目标后不再推进。
        ContrarySolve(0.35f, fminf(global_data.middle_data.l_phi0 + 0.5f, 3.35f), 1U);
        ContrarySolve(0.35f, fminf(global_data.middle_data.r_phi0 + 0.5f, 3.35f), 2U);
        if (global_data.middle_data.l_phi0 > 2.87f && global_data.middle_data.r_phi0 > 2.87f) // 165deg
        {
            global_data.climb_stage = 3U;
        }
    }

    if (global_data.climb_stage == 3U)
    {
        ContrarySolve(0.13f, 3.05f, 1U);
        ContrarySolve(0.13f, 3.05f, 2U);
        if (global_data.middle_data.L_l < 0.20f && global_data.middle_data.L_r < 0.20f)
        {
            global_data.climb_stage = 4U;
        }
    }

    if (global_data.climb_stage == 4U)
    {
        // 回正方向相反，目标不越过最终角度。
        ContrarySolve(0.13f, fmaxf(global_data.middle_data.l_phi0 - 0.5f, 1.39f), 1U);
        ContrarySolve(0.13f, fmaxf(global_data.middle_data.r_phi0 - 0.5f, 1.39f), 2U);
        if (global_data.middle_data.l_phi0 < 1.57f && global_data.middle_data.r_phi0 < 1.57f &&
            global_data.middle_data.L_l < 0.2f && global_data.middle_data.L_r < 0.2f)
        {
            global_data.climb_stage = 0U;
        }
    }
}