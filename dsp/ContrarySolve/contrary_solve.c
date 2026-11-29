//
// Created by ASUS on 2026/11/28.
//

#include "contrary_solve.h"
#include "../LinkageSolution/linkage_solution.h"
#include <math.h>

void ContrarySolve(float l,float phi0,uint8_t side)
{
    const float l1 = 0.21f;
    const float l2 = 0.25f;

    // phi0 直接使用机体系虚拟腿角，与正解中的 phi0 一致。
    float beta = acosf((l * l + l1 * l1 - l2 * l2) / (2.0f * l * l1));
    // 使用当前标定的 phi1 > phi4 分支。
    float phi1 = phi0 + beta;
    float phi4 = phi0 - beta;

    // 转换为电机侧位置目标(rad)，由 pos_send 统一下发。
    if (side == 1U)
    {
        global_data.control_data.pos_lf = transmission * phi1 - lf_offset;
        global_data.control_data.pos_lb = transmission * phi4 - lb_offset;
    }
    else if (side == 2U)
    {
        global_data.control_data.pos_rf = -transmission * phi1 - rf_offset;
        global_data.control_data.pos_rb = -transmission * phi4 - rb_offset;
    }
}