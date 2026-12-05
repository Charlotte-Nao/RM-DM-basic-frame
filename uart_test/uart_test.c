//
// Created by ASUS on 2026/11/29.
//

#include "uart_test.h"
#include "../application/global_data.h"
#include "../bsp/uart/uart.h"
#include "../device/motor/motor.h"
#include "../device/motor/motor_internal.h"
#include "../dsp/math.h"
#include "cmsis_os2.h"

void gimbal_test(void)
{
    struct uart_device *uart1 = uart_get_device("uart1_dma");
    struct motor_device *pitch = motor_get_device("DM4310_PITCH");
    dm4310_data_t *pitch_data = pitch->motor_data;

    uart1->uart_printf(uart1,
        "CAN TX[0x012]=%02X %02X %02X %02X %02X %02X %02X %02X\r\n"
        "CAN RX[0x025]=%02X %02X %02X %02X %02X %02X %02X %02X\r\n",
        (unsigned int)global_data.gimbal_data.can_tx_data[0], (unsigned int)global_data.gimbal_data.can_tx_data[1],
        (unsigned int)global_data.gimbal_data.can_tx_data[2], (unsigned int)global_data.gimbal_data.can_tx_data[3],
        (unsigned int)global_data.gimbal_data.can_tx_data[4], (unsigned int)global_data.gimbal_data.can_tx_data[5],
        (unsigned int)global_data.gimbal_data.can_tx_data[6], (unsigned int)global_data.gimbal_data.can_tx_data[7],
        (unsigned int)global_data.gimbal_data.can_rx_data[0], (unsigned int)global_data.gimbal_data.can_rx_data[1],
        (unsigned int)global_data.gimbal_data.can_rx_data[2], (unsigned int)global_data.gimbal_data.can_rx_data[3],
        (unsigned int)global_data.gimbal_data.can_rx_data[4], (unsigned int)global_data.gimbal_data.can_rx_data[5],
        (unsigned int)global_data.gimbal_data.can_rx_data[6], (unsigned int)global_data.gimbal_data.can_rx_data[7]);

    osDelay(100U);
    uint32_t rx_age_ms = HAL_GetTick() - pitch->last_rx_tick;

    // 力矩以mNm整数打印，避免浮点格式化和整份电机数据拷贝。
    uart1->uart_printf(uart1,
        "PITCH err=0x%X rx_ms=%lu cmd_mNm=%ld fb_mNm=%ld\r\n",
        (unsigned int)pitch_data->error, (unsigned long)rx_age_ms,
        (long)(pitch_data->output_torque_nm * 1000.0f),
        (long)(pitch_data->torque_nm * 1000.0f));
}

void imu_test(void)
{
    struct uart_device *uart1 = uart_get_device("uart1_dma");

    uart1->uart_printf(uart1, "IMU yaw_deg=%.2f roll_deg=%.2f pitch_deg=%.2f\r\n",
        global_data.imu_data.imu_yaw_rad * RAD_TO_DEG,
        global_data.imu_data.imu_roll_rad * RAD_TO_DEG,
        global_data.imu_data.imu_pitch_rad * RAD_TO_DEG);
}