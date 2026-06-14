#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

/* 手势类型定义 */
#define GESTURE_FIST     0
#define GESTURE_POINT    1
#define GESTURE_OPEN     2
#define GESTURE_UNKNOWN  3

/* 手势数据结构 */
typedef struct
{
    uint8_t gesture_type;   // 0=FIST, 1=POINT, 2=OPEN, 3=UNKNOWN
    uint16_t center_x;      // 手掌中心 X 坐标
    uint16_t center_y;      // 手掌中心 Y 坐标
    uint16_t area;          // 肤色区域面积
} gesture_data_t;

/**
 * @brief 注册手势检测任务
 * 
 * @param frame_i         输入图像队列 (camera_fb_t *)
 * @param event           事件队列 (未使用，可传 NULL)
 * @param result          输出结果队列 (gesture_data_t)
 * @param frame_o         输出图像队列 (未使用，可传 NULL)
 * @param camera_fb_return 是否归还 camera frame buffer
 */
void register_gesture_detection(const QueueHandle_t frame_i,
                                const QueueHandle_t event,
                                const QueueHandle_t result,
                                const QueueHandle_t frame_o,
                                const bool camera_fb_return);
