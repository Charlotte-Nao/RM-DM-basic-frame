//
// Created by ASUS on 2026/11/29.
//

#include "uart_test.h"
#include "../application/global_data.h"
#include "../bsp/uart/uart.h"
#include "../device/motor/motor.h"
#include "../dsp/math.h"

void gimbal_test(void)
{
    struct uart_device *uart1 = uart_get_device("uart1_dma");
    struct motor_device *pitch = motor_get_device("DM4310_PITCH");
    float position = 0.0f;
    pitch->get_status(pitch, "POS", &position);

    uart1->uart_printf(uart1,
        "CAN TX[0x012]=%02X %02X %02X %02X %02X %02X %02X %02X\r\n"
        "CAN RX[0x025]=%02X %02X %02X %02X %02X %02X %02X %02X\r\n"
        "GIMBAL mode=%u ch3=%d world_pitch_deg=%.2f target_deg=%.2f actual_deg=%.2f yaw_deg=%.2f pitch_deg=%.2f\r\n",
        (unsigned int)global_data.gimbal_data.can_tx_data[0], (unsigned int)global_data.gimbal_data.can_tx_data[1],
        (unsigned int)global_data.gimbal_data.can_tx_data[2], (unsigned int)global_data.gimbal_data.can_tx_data[3],
        (unsigned int)global_data.gimbal_data.can_tx_data[4], (unsigned int)global_data.gimbal_data.can_tx_data[5],
        (unsigned int)global_data.gimbal_data.can_tx_data[6], (unsigned int)global_data.gimbal_data.can_tx_data[7],
        (unsigned int)global_data.gimbal_data.can_rx_data[0], (unsigned int)global_data.gimbal_data.can_rx_data[1],
        (unsigned int)global_data.gimbal_data.can_rx_data[2], (unsigned int)global_data.gimbal_data.can_rx_data[3],
        (unsigned int)global_data.gimbal_data.can_rx_data[4], (unsigned int)global_data.gimbal_data.can_rx_data[5],
        (unsigned int)global_data.gimbal_data.can_rx_data[6], (unsigned int)global_data.gimbal_data.can_rx_data[7],
        (unsigned int)global_data.gimbal_data.mode,
        (int)global_data.gimbal_data.pitch_ch3,
        global_data.gimbal_data.pitch_target_rad * RAD_TO_DEG,
        global_data.gimbal_data.pitch_motor_target_rad * RAD_TO_DEG,
        position * RAD_TO_DEG,
        global_data.imu_data.imu_yaw_rad * RAD_TO_DEG,
        global_data.imu_data.imu_pitch_rad * RAD_TO_DEG);
}

void imu_test(void)
{
    struct uart_device *uart1 = uart_get_device("uart1_dma");

    uart1->uart_printf(uart1, "IMU yaw_deg=%.2f roll_deg=%.2f pitch_deg=%.2f\r\n",
        global_data.imu_data.imu_yaw_rad * RAD_TO_DEG,
        global_data.imu_data.imu_roll_rad * RAD_TO_DEG,
        global_data.imu_data.imu_pitch_rad * RAD_TO_DEG);
}