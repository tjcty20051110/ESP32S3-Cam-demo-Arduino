#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#define GRID_SIZE 7
#define FEATURE_DIM (GRID_SIZE * GRID_SIZE) /* 49 */

/**
 * @brief 手写数字识别结果
 */
typedef struct
{
  uint8_t digit;       /* 识别出的数字 0-9，255 表示未识别 */
  uint8_t confidence;  /* 置信度 0-100 */
  uint8_t center_x;    /* 数字区域中心 X */
  uint8_t center_y;    /* 数字区域中心 Y */
} digit_detection_result_t;

void register_digit_detection(const QueueHandle_t frame_i,
                              const QueueHandle_t event,
                              const QueueHandle_t result,
                              const QueueHandle_t frame_o,
                              const bool camera_fb_return);
