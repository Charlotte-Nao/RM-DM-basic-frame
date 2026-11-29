//
// Created by ASUS on 2026/9/4.
//

#ifndef DM_CAN_ALL_H
#define DM_CAN_ALL_H

#include "can_receive.h"
#include "can_send.h"

/*
 * can id信息：
 * CAN1（底盘板CAN3与云台板CAN1通信）：
 * 底盘信息id:0x025（底盘发送，字节0~1为大端有符号ch3，字节2为mode：0失能、1使能）
 * 云台Yaw信息id:0x012（云台发送，前4字节为小端float，单位rad）
 *
 * CAN2（Pitch电机与摩擦轮）：
 * Pitch电机控制id:0x055
 * Pitch电机反馈id:0x066
 * 摩擦轮公共控制id:0x200
 * 左摩擦轮反馈id:0x201
 * 右摩擦轮反馈id:0x202
 */
#endif //DM_CAN_ALL_H