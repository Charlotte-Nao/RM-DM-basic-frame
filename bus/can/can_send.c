//
// Created by ASUS on 2026/9/4.
//

#include "can_send.h"
#include "fdcan.h"
#include "../../application/global_data.h"
#include <string.h>

void gimbal_send(int16_t ch3)
{
    FDCAN_TxHeaderTypeDef header = {0};
    uint8_t data[8] = {0};
    uint16_t pitch_channel = (uint16_t)ch3;

    header.Identifier = 0x25U;
    header.IdType = FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = FDCAN_DLC_BYTES_8;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    header.MessageMarker = 0U;

    // 字节0~1为大端有符号ch3，字节2为云台使能，字节3为摩擦轮开关，字节4~7补0。
    data[0] = (uint8_t)(pitch_channel >> 8);
    data[1] = (uint8_t)pitch_channel;
    data[2] = (global_data.gimnbal_able == 1U) ? 1U : 0U;
    data[3] = global_data.shoot_mode;
    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan3, &header, data) == HAL_OK)
    {
        for (int i = 0; i < 8; ++i)
        {
            global_data.gimbal_data.can_tx_data[i] = data[i];
        }
    }
}

void gimbal_receive(const uint8_t frame[8])
{
    float yaw;

    for (int i = 0; i < 8; ++i)
    {
        global_data.gimbal_data.can_rx_data[i] = frame[i];
    }

    // 0x12前4字节为小端float，单位rad，其余4字节保留。
    memcpy(&yaw, frame, sizeof(yaw));
    global_data.gimbal_data.gimbal_yaw_rad = yaw;
    global_data.gimbal_data.gimbal_yaw_ready = 1U;
}