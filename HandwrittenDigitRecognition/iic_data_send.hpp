#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

/**
 * @brief IIC 发送数据结构
 * 
 * 数据格式：
 * - data[0]：识别数字（0-9），255 表示未识别
 * - data[1]：置信度（0-100）
 * - data[2]：数字区域中心 X 坐标
 * - data[3]：数字区域中心 Y 坐标
 */
typedef struct
{
  uint8_t digit;
  uint8_t confidence;
  uint8_t center_x;
  uint8_t center_y;
} iic_send_data_t;


void register_iic_data_send(const QueueHandle_t result_i,
                            const QueueHandle_t result_o);
