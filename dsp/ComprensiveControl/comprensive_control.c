//
// Created by ASUS on 2026/11/2.
//

#include "comprensive_control.h"
#include "../../application/global_data.h"
#include "../../device/motor/motor.h"
#include "../State/state.h"
#include "../LinkageSolution/linkage_solution.h"
#include "../math.h"
#include <math.h>

float steering_scale = 0.25f;
float steering_speed = 2.5f; // ch0满杆对应的整车目标角速度，rad/s
float chase_yaw_offset = 0.0f; // yaw电机零偏

float chase_kp = 1.5f;
float chase_kd = 0.5f;

float steering_yaw_rate(void)
{
    int16_t ch0 = global_data.remote_data.rc.ch0;
    if (global_data.spining_mode == 1U || (ch0 > -20 && ch0 < 20))
    {
        return 0.0f;
    }

    // 沿用原手动转向方向：ch0正值使左轮加、右轮减。
    return -ch0 / 660.0f * steering_speed;
}

void chassis_chase(void)
{
    if (global_data.gimnbal_able != 1U)
    {
        return;
    }

    struct motor_device *yaw_motor = motor_get_device("GM6020_YAW");
    float position = 0.0f;
    yaw_motor->get_status(yaw_motor, "POS", &position);
    // 沿用云台控制中编码器与世界Yaw同向的定义。
    float yaw_error = remainderf( - position + chase_yaw_offset, TWO_PI);
    float yaw_rate = global_data.imu_data.imu_yaw_dot_rad_s;
    float yaw_rate_set = steering_yaw_rate();
    float torque = chase_kp * yaw_error + chase_kd * (yaw_rate_set - yaw_rate);

    global_data.gimbal_data.chase_error_rad = yaw_error;
    global_data.gimbal_data.chase_yaw_dot_rad_s = yaw_rate;
    global_data.gimbal_data.chase_torque = torque;

    global_data.control_data.T_w_l -= torque / 2.0f;
    global_data.control_data.T_w_r += torque / 2.0f;
}

void spinning_top(void)
{
    float spinning_speed = 10.0f; // 小陀螺角速度，rad/s
    static  float spinning_kp = 1.0f;
    float torque = spinning_kp * (spinning_speed - global_data.imu_data.imu_yaw_dot_rad_s);

    global_data.control_data.T_w_l -= torque / 2.0f;
    global_data.control_data.T_w_r += torque / 2.0f;
}
void steering_control(void)
{
    float torque = global_data.remote_data.rc.ch0 / 660.0f * 4.0f * steering_scale;

    global_data.control_data.T_w_l += torque / 2.0f;
    global_data.control_data.T_w_r -= torque / 2.0f;
}
void equalize_roll(void)
{

}
void equalize_phi0(void)
{
    const float kp = 30.0f;
    const float kd = 3.0f;

    // 角度差取右减左，角度为 rad，角速度为 rad/s。
    float phi0_error = global_data.middle_data.r_phi0 - global_data.middle_data.l_phi0;
    float phi0_rate_error = global_data.middle_data.r_phi0_dot - global_data.middle_data.l_phi0_dot;
    float torque = -kp * phi0_error - kd * phi0_rate_error;

    global_data.control_data.T_p_l -= torque;
    global_data.control_data.T_p_r += torque;
}

void torque_send(void)
{
    struct motor_device *lf_motor = motor_get_device("DM8009P_LF");
    struct motor_device *lb_motor = motor_get_device("DM_8009P_LB");
    struct motor_device *rf_motor = motor_get_device("DM_8009P_RF");
    struct motor_device *rb_motor = motor_get_device("DM_8009P_RB");
    struct motor_device *wheel_l = motor_get_device("M3508_L");
    struct motor_device *wheel_r = motor_get_device("M3508_R");

    // 从逆解位置控制切回纯力控，关闭关节电机的位置环和速度环。
    const float zero_kp = 0.0f;
    struct motor_device *joint_motors[4] = {lf_motor, lb_motor, rf_motor, rb_motor};
    for (int i = 0; i < 4; ++i)
    {
        joint_motors[i]->set_para(joint_motors[i], "POS_KP", &zero_kp);
        joint_motors[i]->set_para(joint_motors[i], "VEL_KP", &zero_kp);
    }

    float F_l = global_data.control_data.F_l;
    float F_r = global_data.control_data.F_r;
    float T_p_l = global_data.control_data.T_p_l;
    float T_p_r = global_data.control_data.T_p_r;

    // 雅可比转置将腿轴向力和髋部力矩映射到电机侧，右侧反向。
    global_data.control_data.tao_lf = (global_data.middle_data.Jl[0][0] * F_l + global_data.middle_data.Jl[1][0] * T_p_l) / transmission;
    global_data.control_data.tao_lb = (global_data.middle_data.Jl[0][1] * F_l + global_data.middle_data.Jl[1][1] * T_p_l) / transmission;
    global_data.control_data.tao_rf = -(global_data.middle_data.Jr[0][0] * F_r + global_data.middle_data.Jr[1][0] * T_p_r) / transmission;
    global_data.control_data.tao_rb = -(global_data.middle_data.Jr[0][1] * F_r + global_data.middle_data.Jr[1][1] * T_p_r) / transmission;

    lf_motor->set_target(lf_motor, 4, 0.0f, 0.0f, 0.0f, global_data.control_data.tao_lf);
    lb_motor->set_target(lb_motor, 4, 0.0f, 0.0f, 0.0f, global_data.control_data.tao_lb);
    rf_motor->set_target(rf_motor, 4, 0.0f, 0.0f, 0.0f, global_data.control_data.tao_rf);
    rb_motor->set_target(rb_motor, 4, 0.0f, 0.0f, 0.0f, global_data.control_data.tao_rb);

    // 轮端力矩转换为电机侧力矩，左轮反转为建模正方向。
    wheel_l->set_target(wheel_l, 4, 0.0f, 0.0f, 0.0f, -global_data.control_data.T_w_l / wheel_transmission);
    wheel_r->set_target(wheel_r, 4, 0.0f, 0.0f, 0.0f, global_data.control_data.T_w_r / wheel_transmission);
}
void pos_send(void)
{
    struct motor_device *lf_motor = motor_get_device("DM8009P_LF");
    struct motor_device *lb_motor = motor_get_device("DM_8009P_LB");
    struct motor_device *rf_motor = motor_get_device("DM_8009P_RF");
    struct motor_device *rb_motor = motor_get_device("DM_8009P_RB");
    struct motor_device *wheel_l = motor_get_device("M3508_L");
    struct motor_device *wheel_r = motor_get_device("M3508_R");

    // 摆腿、回正用小增益，收腿阶段提高出力。
    float pos_kp = 3.0f;
    float vel_kp = 2.0f;
    if (global_data.climb_stage == 3U)
    {
        pos_kp = 10.0f;
        vel_kp = 4.0f;
    }
    struct motor_device *joint_motors[4] = {lf_motor, lb_motor, rf_motor, rb_motor};
    for (int i = 0; i < 4; ++i)
    {
        joint_motors[i]->set_para(joint_motors[i], "POS_KP", &pos_kp);
        joint_motors[i]->set_para(joint_motors[i], "VEL_KP", &vel_kp);
    }

    // 目标已包含零偏和传动比，直接按电机侧位置下发。
    lf_motor->set_target(lf_motor, 1, global_data.control_data.pos_lf);
    lb_motor->set_target(lb_motor, 1, global_data.control_data.pos_lb);
    rf_motor->set_target(rf_motor, 1, global_data.control_data.pos_rf);
    rb_motor->set_target(rb_motor, 1, global_data.control_data.pos_rb);

    // 位控爬阶时轮力矩由 CRclimb 置零。
    wheel_l->set_target(wheel_l, 4, 0.0f, 0.0f, 0.0f, -global_data.control_data.T_w_l / wheel_transmission);
    wheel_r->set_target(wheel_r, 4, 0.0f, 0.0f, 0.0f, global_data.control_data.T_w_r / wheel_transmission);
}

