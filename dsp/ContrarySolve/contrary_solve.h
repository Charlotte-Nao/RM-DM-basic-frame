//
// Created by ASUS on 2026/11/28.
//

#ifndef DM_CONTRARY_SOLVE_H
#define DM_CONTRARY_SOLVE_H
#include <stdint.h>

//l 为目标腿长(m)，phi0 为机体系虚拟腿角(rad，竖直为PI/2)，side=1 左腿、side=2 右腿。
void ContrarySolve(float l,float phi0,uint8_t side);
#endif //DM_CONTRARY_SOLVE_H