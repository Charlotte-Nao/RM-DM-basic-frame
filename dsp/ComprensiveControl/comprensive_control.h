//
// Created by ASUS on 2026/11/2.
//

#ifndef DM_COMPRENSIVE_CONTROL_H
#define DM_COMPRENSIVE_CONTROL_H

extern float chase_yaw_offset;

void pos_send(void);
void torque_send(void);
void equalize_phi0(void);
void steering_control(void);
float steering_yaw_rate(void);
void chassis_chase(void);
void equalize_roll(void);
void spinning_top(void);

#endif //DM_COMPRENSIVE_CONTROL_H