#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include <stdint.h>

typedef struct
{
  int16_t dx;
  int16_t dy;
  uint8_t map_point_count;
  uint8_t feature_count;
} iic_send_data_t;


void register_iic_data_send(const QueueHandle_t result_i,
                            const QueueHandle_t result_o);
