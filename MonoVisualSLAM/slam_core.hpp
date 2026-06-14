#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include <stdint.h>

typedef struct
{
    int16_t x;
    int16_t y;
    int16_t id;
} slam_corner_t;

typedef struct
{
    float wx;
    float wy;
    float wz;
    uint16_t obs_count;
} map_point_t;

typedef struct
{
    uint8_t feature_count;
    uint8_t tracked_count;
    uint8_t map_point_count;
    int16_t dx;
    int16_t dy;
} slam_result_t;

void register_mono_slam(const QueueHandle_t frame_i,
                        const QueueHandle_t event,
                        const QueueHandle_t result,
                        const QueueHandle_t frame_o,
                        const bool camera_fb_return);
