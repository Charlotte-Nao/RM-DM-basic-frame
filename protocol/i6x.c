//
// Created by ASUS on 2026/12/3.
//

#include "i6x.h"
#include "../application/global_data.h"
#include <math.h>
#include <string.h>

static uint8_t i6x_frame_buffer[I6X_FRAME_LENGTH];
static uint16_t i6x_frame_length = 0U;

static int16_t map_to_660(int16_t value)
{
    if (value >= 0)
    {
        return (int16_t)floorf(value * (660.0f / 783.0f) + 0.5f);
    }
    return (int16_t)floorf(value * (660.0f / 784.0f) + 0.5f);
}

static void i6x_unpack_frame(const uint8_t frame[I6X_FRAME_LENGTH])
{
    int16_t value[10];

    // CH1~CH10依次为四个摇杆、VrA、VrB、SwA、SwB、SwC、SwD。
    for (int i = 0; i < 10; ++i)
    {
        uint16_t bit = (uint16_t)(i * 11);
        uint16_t byte = (uint16_t)(1U + bit / 8U);
        uint32_t packed = (uint32_t)frame[byte] | ((uint32_t)frame[byte + 1U] << 8)
            | ((uint32_t)frame[byte + 2U] << 16);
        value[i] = (int16_t)((packed >> (bit % 8U)) & 0x07FFU) - 1024;
    }

    global_data.remote_data.i6x.ch1 = map_to_660(value[0]);
    global_data.remote_data.i6x.ch2 = map_to_660(value[1]);
    global_data.remote_data.i6x.ch3 = map_to_660(value[2]);
    global_data.remote_data.i6x.ch4 = map_to_660(value[3]);
    global_data.remote_data.i6x.ch5 = map_to_660(value[4]);
    global_data.remote_data.i6x.ch6 = map_to_660(value[5]);

    // 沿用参考文档方向：原始值小于中位为上，大于中位为下。
    global_data.remote_data.i6x.s1 = (value[6] < 0) ? I6X_SW_UP : (value[6] > 0) ? I6X_SW_DOWN : I6X_SW_MID;
    global_data.remote_data.i6x.s2 = (value[7] < 0) ? I6X_SW_UP : (value[7] > 0) ? I6X_SW_DOWN : I6X_SW_MID;
    global_data.remote_data.i6x.s3 = (value[8] < 0) ? I6X_SW_UP : (value[8] > 0) ? I6X_SW_DOWN : I6X_SW_MID;
    global_data.remote_data.i6x.s4 = (value[9] < 0) ? I6X_SW_UP : (value[9] > 0) ? I6X_SW_DOWN : I6X_SW_MID;

    global_data.remote_data.i6x.frame_lost = (frame[23] >> 2) & 0x01U;
    global_data.remote_data.i6x.failsafe = (frame[23] >> 3) & 0x01U;
}

int i6x_parse(const uint8_t *data, uint16_t length)
{
    int count = 0;

    if (data == NULL)
    {
        return -1;
    }

    for (uint16_t i = 0U; i < length; ++i)
    {
        if (i6x_frame_length == 0U && data[i] != 0x0FU)
        {
            continue;
        }

        i6x_frame_buffer[i6x_frame_length++] = data[i];
        if (i6x_frame_length == I6X_FRAME_LENGTH)
        {
            if (i6x_frame_buffer[0] == 0x0FU && i6x_frame_buffer[24] == 0x00U)
            {
                i6x_unpack_frame(i6x_frame_buffer);
                count++;
                i6x_frame_length = 0U;
            }
            else
            {
                // 错位时滑动一个字节，继续查找完整帧。
                memmove(i6x_frame_buffer, i6x_frame_buffer + 1U, I6X_FRAME_LENGTH - 1U);
                i6x_frame_length = I6X_FRAME_LENGTH - 1U;
            }
        }
    }

    return count;
}