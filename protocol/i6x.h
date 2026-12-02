//
// Created by ASUS on 2026/12/3.
//

#ifndef DM_I6X_H
#define DM_I6X_H

#include <stdint.h>

#define I6X_FRAME_LENGTH 25U
#define I6X_SW_UP       1
#define I6X_SW_MID      0
#define I6X_SW_DOWN     (-1)

// 解析SBUS字节流，写入global_data.remote_data.i6x，不修改原rc数据。
// 返回有效帧数，0表示尚无有效帧，-1表示参数错误。
int i6x_parse(const uint8_t *data, uint16_t length);

#endif //DM_I6X_H