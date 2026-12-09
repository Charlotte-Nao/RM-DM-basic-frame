//
// Created by ASUS on 2026/10/15.
//

#include "leg_length.h"
#include "../LinkageSolution/linkage_solution.h"
#include "../math.h"
#include "../../device/motor/motor_internal.h"
#include <math.h>

/**
 * 本函数进行腿长pd控制
 * 功能为进行腿长pd控制与气弹簧解算，腿长误差经过pd解算后得到F，与气弹簧力减去得到实际F
 * 输入VMC解算得到的实际腿长
 * 输出VMC控制量F
 **/

float F_spring_divid_l, F_spring_divid_r;
float target_length_l, target_length_r;

float kp = 1000.0f;
float ki = 0.0f;
float kd = 120.0f;
float F_spring = 400.0f;
float F_feedback_half = 50.0f; // 半车质量
// float F_feedback_half = 0.0f; // 半车质量

void leg_pd(void)
{
    float F_l, F_r;

    // 遥控器控制腿长，用于测试
    // ch1 对应左腿，ch3 对应右腿；-660~660 映射到 0.15~0.40 m,中位 265mm
    // global_data.control_data.L_l = 0.15f + (global_data.remote_data.rc.ch2 + 660.0f) * (0.35f - 0.15f) / 1320.0f;
    // global_data.control_data.L_r = 0.15f + (global_data.remote_data.rc.ch2 + 660.0f) * (0.35f - 0.15f) / 1320.0f;

    global_data.control_data.L_l = 0.15f;
    global_data.control_data.L_r = 0.15f;

    if (global_data.control_data.L_l == 0.0f || global_data.control_data.L_r == 0.0f)
    {
        global_data.control_data.L_l = 0.15f;
        global_data.control_data.L_r = 0.15f;
    }

    // 大跳部分腿长变化
    // 准备起跳,压缩腿长
    if (global_data.jump_stage == 1U)
    {
        global_data.control_data.L_l = 0.15f;
        global_data.control_data.L_r = 0.15f;
    }
    if (global_data.jump_stage == 2U || global_data.jump_stage == 3U)
    {
        global_data.control_data.L_l = 0.35f;
        global_data.control_data.L_r = 0.35f;
    }
    if (global_data.jump_stage == 4U)
    {
        global_data.control_data.L_l = 0.23f;
        global_data.control_data.L_r = 0.23f;
    }
    if (global_data.climb_stage == 1U || global_data.climb_stage == 2U)
    {
        global_data.control_data.L_l = 0.35f;
        global_data.control_data.L_r = 0.35f;
    }
    if (global_data.climb_stage == 3U || global_data.climb_stage == 4U )
    {

        global_data.control_data.L_r = 0.13f;
        global_data.control_data.L_l = 0.13f;
    }
    if (global_data.save_stage == 2U || global_data.save_stage == 3U)
    {

        global_data.control_data.L_r = 0.10f;
        global_data.control_data.L_l = 0.10f;
    }

    // 设置腿长target，测试阶段设置为0.15m
    target_length_l = global_data.control_data.L_l;
    target_length_r = global_data.control_data.L_r;


    float error_l = target_length_l - global_data.middle_data.L_l;
    float error_r = target_length_r - global_data.middle_data.L_r;
    float abs_error_l = fabsf(error_l);
    float abs_error_r = fabsf(error_r);

    // 腿长追踪pd变化
    if (abs_error_l >= 0.08f && abs_error_r >= 0.08f)
    {
        kp = 1200.0f;
    }
    else if (abs_error_l > 0.04f && abs_error_r > 0.04f)
    {
        kp = 1200.0f + ((0.08f - abs_error_l) + (0.08f - abs_error_r)) / 2.0f / 0.04f * 2000.0f;
    }
    else if (abs_error_l <= 0.04f && abs_error_r <= 0.04f)
    {
        kp = 3000.0f;
    }

    //大跳部分pd变化

    if (global_data.jump_stage == 2U)
    {
        kp = 3000.0f;
        kd = 50.0f;
    }
    if (global_data.jump_stage != 2U)
    {
        kd = 120.0f;
    }

    F_l = kp * error_l - kd * global_data.middle_data.L_l_dot;
    F_r = kp * error_r - kd * global_data.middle_data.L_r_dot;

    // 重力前馈
    if (global_data.jump_stage != 3U && global_data.jump_stage != 4U
        && global_data.climb_stage != 2U && global_data.climb_stage != 3U && global_data.climb_stage != 4U
        && global_data.save_stage != 2U && global_data.save_stage != 3U)
    {
        F_l += F_feedback_half;
        F_r += F_feedback_half;
    }


    // 气弹簧解算，在长腿长段正常，短腿长段结算偏差较大
    const float q1 = 0.21f;
    const float q2 = 0.25f;
    const float s2 = 0.04863f;
    const float s3 = 0.20039f;
    const float alpha = 14.02f * DEG_TO_RAD;
    float length_l = global_data.middle_data.L_l;
    float length_r = global_data.middle_data.L_r;
    float spring_cos_l = (q1 * q1 + q2 * q2 - length_l * length_l) / (2.0f * q1 * q2);
    float spring_cos_r = (q1 * q1 + q2 * q2 - length_r * length_r) / (2.0f * q1 * q2);

    F_spring_divid_l = 0.0f;
    F_spring_divid_r = 0.0f;

    // 留数值容差避开退化端点。
    if (length_l > 0.0f && spring_cos_l > -0.999999f && spring_cos_l < 0.999999f)
    {
        float spring_angle_l = acosf(spring_cos_l);
        float spring_length_l = sqrtf(s2 * s2 + s3 * s3 - 2.0f * s2 * s3 * cosf(spring_angle_l - alpha));
        F_spring_divid_l = F_spring * length_l * s2 * s3 * sinf(spring_angle_l - alpha) /
            (spring_length_l * q1 * q2 * sinf(spring_angle_l));
    }

    if (length_r > 0.0f && spring_cos_r > -0.999999f && spring_cos_r < 0.999999f)
    {
        float spring_angle_r = acosf(spring_cos_r);
        float spring_length_r = sqrtf(s2 * s2 + s3 * s3 - 2.0f * s2 * s3 * cosf(spring_angle_r - alpha));
        F_spring_divid_r = F_spring * length_r * s2 * s3 * sinf(spring_angle_r - alpha) /
            (spring_length_r * q1 * q2 * sinf(spring_angle_r));
    }

    global_data.middle_data.F_spring_divid_l = F_spring_divid_l;
    global_data.middle_data.F_spring_divid_r = F_spring_divid_r;

    if (global_data.jump_stage != 2U)
    {
        F_l = F_l - F_spring_divid_l;
        F_r = F_r - F_spring_divid_r;
    }


    global_data.control_data.F_l = F_l;
    global_data.control_data.F_r = F_r;

    // // 下发力矩，测试使用
    // // jacobian 为F到phi的映射，phi到电机映射l为-，r为+。电机本身自带负转换，因此最终F映射至电机，l为正，r为负
    //
    // float tao_lf = global_data.middle_data.Jl[0][0] * F_l / transmission;
    // float tao_lb = global_data.middle_data.Jl[0][1] * F_l / transmission;
    // float tao_rf = -global_data.middle_data.Jr[0][0] * F_r / transmission;
    // float tao_rb = -global_data.middle_data.Jr[0][1] * F_r / transmission;
    //
    //
    // struct motor_device *lf_motor = motor_get_device("DM8009P_LF");
    // struct motor_device *lb_motor = motor_get_device("DM_8009P_LB");
    // struct motor_device *rf_motor = motor_get_device("DM_8009P_RF");
    // struct motor_device *rb_motor = motor_get_device("DM_8009P_RB");
    //
    // lf_motor->set_target(lf_motor, 4, 0.0f, 0.0f, 0.0f, tao_lf);
    // lb_motor->set_target(lb_motor, 4, 0.0f, 0.0f, 0.0f, tao_lb);
    // rf_motor->set_target(rf_motor, 4, 0.0f, 0.0f, 0.0f, tao_rf);
    // rb_motor->set_target(rb_motor, 4, 0.0f, 0.0f, 0.0f, tao_rb);

}