#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "gesture_detection.hpp"

/**
 * @brief IIC 数据发送结构
 * 
 * 数据包格式（5 字节）：
 * - Byte 0: 手势类型 (0=FIST, 1=POINT, 2=OPEN, 3=UNKNOWN)
 * - Byte 1: 中心 X 坐标高字节
 * - Byte 2: 中心 X 坐标低字节
 * - Byte 3: 中心 Y 坐标高字节
 * - Byte 4: 中心 Y 坐标低字节
 * - Byte 5: 面积高字节
 * - Byte 6: 面积低字节
 */
typedef struct
{
    uint8_t gesture_type;   // 手势类型
    uint16_t center_x;      // 中心 X
    uint16_t center_y;      // 中心 Y
    uint16_t area;          // 面积
} send_gesture_data_t;

/**
 * @brief 注册 IIC 从机数据发送任务
 * 
 * @param result_i  输入结果队列 (gesture_data_t)
 * @param result_o  输出队列 (未使用，可传 NULL)
 */
void register_iic_data_send(const QueueHandle_t result_i,
                            const QueueHandle_t result_o);
