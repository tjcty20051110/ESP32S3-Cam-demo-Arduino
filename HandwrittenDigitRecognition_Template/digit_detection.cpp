#include "digit_detection.hpp"
#include "esp_log.h"
#include "esp_camera.h"
#include <string.h>
#include <math.h>

#define TAG "digit_detection"

#define THRESHOLD 80
#define MIN_DIGIT_AREA 80
#define MAX_DIGIT_AREA 12000

static QueueHandle_t xQueueFrameI = NULL;
static QueueHandle_t xQueueEvent = NULL;
static QueueHandle_t xQueueFrameO = NULL;
static QueueHandle_t xQueueResult = NULL;
static bool gReturnFB = true;

static digit_detection_result_t detect_result;

/* 7x7 特征模板：每个数字的典型像素密度特征（0.0~1.0），硬编码 */
static const float digit_templates[10][FEATURE_DIM] = {
    /* 0 */
    {
        0.0, 0.3, 0.7, 0.7, 0.7, 0.3, 0.0,
        0.3, 0.7, 0.3, 0.0, 0.3, 0.7, 0.3,
        0.7, 0.3, 0.0, 0.0, 0.0, 0.3, 0.7,
        0.7, 0.3, 0.0, 0.0, 0.0, 0.3, 0.7,
        0.7, 0.3, 0.0, 0.0, 0.0, 0.3, 0.7,
        0.3, 0.7, 0.3, 0.0, 0.3, 0.7, 0.3,
        0.0, 0.3, 0.7, 0.7, 0.7, 0.3, 0.0
    },
    /* 1 */
    {
        0.0, 0.0, 0.3, 0.7, 0.0, 0.0, 0.0,
        0.0, 0.0, 0.7, 0.7, 0.0, 0.0, 0.0,
        0.0, 0.0, 0.3, 0.7, 0.0, 0.0, 0.0,
        0.0, 0.0, 0.3, 0.7, 0.0, 0.0, 0.0,
        0.0, 0.0, 0.3, 0.7, 0.0, 0.0, 0.0,
        0.0, 0.0, 0.3, 0.7, 0.0, 0.0, 0.0,
        0.0, 0.3, 0.7, 0.7, 0.3, 0.0, 0.0
    },
    /* 2 */
    {
        0.0, 0.3, 0.7, 0.7, 0.7, 0.3, 0.0,
        0.3, 0.7, 0.3, 0.0, 0.0, 0.7, 0.3,
        0.0, 0.0, 0.0, 0.0, 0.3, 0.7, 0.3,
        0.0, 0.0, 0.3, 0.7, 0.7, 0.3, 0.0,
        0.0, 0.7, 0.7, 0.3, 0.0, 0.0, 0.0,
        0.7, 0.7, 0.3, 0.0, 0.0, 0.0, 0.0,
        0.7, 0.7, 0.7, 0.7, 0.7, 0.7, 0.7
    },
    /* 3 */
    {
        0.0, 0.3, 0.7, 0.7, 0.7, 0.3, 0.0,
        0.3, 0.7, 0.3, 0.0, 0.0, 0.7, 0.3,
        0.0, 0.0, 0.0, 0.0, 0.3, 0.7, 0.3,
        0.0, 0.0, 0.7, 0.7, 0.7, 0.3, 0.0,
        0.0, 0.0, 0.0, 0.0, 0.3, 0.7, 0.3,
        0.3, 0.7, 0.3, 0.0, 0.0, 0.7, 0.3,
        0.0, 0.3, 0.7, 0.7, 0.7, 0.3, 0.0
    },
    /* 4 */
    {
        0.0, 0.0, 0.0, 0.3, 0.7, 0.3, 0.0,
        0.0, 0.0, 0.3, 0.7, 0.7, 0.3, 0.0,
        0.0, 0.3, 0.7, 0.3, 0.7, 0.3, 0.0,
        0.3, 0.7, 0.3, 0.0, 0.7, 0.3, 0.0,
        0.7, 0.7, 0.7, 0.7, 0.7, 0.7, 0.7,
        0.0, 0.0, 0.0, 0.0, 0.7, 0.3, 0.0,
        0.0, 0.0, 0.0, 0.0, 0.7, 0.3, 0.0
    },
    /* 5 */
    {
        0.7, 0.7, 0.7, 0.7, 0.7, 0.7, 0.7,
        0.7, 0.3, 0.0, 0.0, 0.0, 0.0, 0.0,
        0.7, 0.7, 0.7, 0.7, 0.7, 0.3, 0.0,
        0.0, 0.3, 0.7, 0.7, 0.7, 0.7, 0.3,
        0.0, 0.0, 0.0, 0.0, 0.0, 0.7, 0.3,
        0.3, 0.7, 0.3, 0.0, 0.3, 0.7, 0.3,
        0.0, 0.3, 0.7, 0.7, 0.7, 0.3, 0.0
    },
    /* 6 */
    {
        0.0, 0.3, 0.7, 0.7, 0.7, 0.3, 0.0,
        0.3, 0.7, 0.3, 0.0, 0.0, 0.0, 0.0,
        0.7, 0.3, 0.0, 0.0, 0.0, 0.0, 0.0,
        0.7, 0.7, 0.7, 0.7, 0.7, 0.3, 0.0,
        0.7, 0.3, 0.0, 0.0, 0.3, 0.7, 0.3,
        0.7, 0.3, 0.0, 0.0, 0.3, 0.7, 0.3,
        0.0, 0.3, 0.7, 0.7, 0.7, 0.3, 0.0
    },
    /* 7 */
    {
        0.7, 0.7, 0.7, 0.7, 0.7, 0.7, 0.7,
        0.0, 0.0, 0.0, 0.0, 0.3, 0.7, 0.3,
        0.0, 0.0, 0.0, 0.3, 0.7, 0.3, 0.0,
        0.0, 0.0, 0.3, 0.7, 0.3, 0.0, 0.0,
        0.0, 0.3, 0.7, 0.3, 0.0, 0.0, 0.0,
        0.0, 0.3, 0.7, 0.0, 0.0, 0.0, 0.0,
        0.0, 0.3, 0.7, 0.0, 0.0, 0.0, 0.0
    },
    /* 8 */
    {
        0.0, 0.3, 0.7, 0.7, 0.7, 0.3, 0.0,
        0.3, 0.7, 0.3, 0.0, 0.3, 0.7, 0.3,
        0.3, 0.7, 0.3, 0.0, 0.3, 0.7, 0.3,
        0.0, 0.3, 0.7, 0.7, 0.7, 0.3, 0.0,
        0.3, 0.7, 0.3, 0.0, 0.3, 0.7, 0.3,
        0.3, 0.7, 0.3, 0.0, 0.3, 0.7, 0.3,
        0.0, 0.3, 0.7, 0.7, 0.7, 0.3, 0.0
    },
    /* 9 */
    {
        0.0, 0.3, 0.7, 0.7, 0.7, 0.3, 0.0,
        0.3, 0.7, 0.3, 0.0, 0.3, 0.7, 0.3,
        0.3, 0.7, 0.3, 0.0, 0.3, 0.7, 0.3,
        0.0, 0.3, 0.7, 0.7, 0.7, 0.7, 0.3,
        0.0, 0.0, 0.0, 0.0, 0.3, 0.7, 0.3,
        0.3, 0.7, 0.3, 0.0, 0.3, 0.7, 0.3,
        0.0, 0.3, 0.7, 0.7, 0.7, 0.3, 0.0
    }
};

static inline uint8_t rgb565_to_gray(uint16_t pixel)
{
    uint8_t r = (pixel >> 11) & 0x1F;
    uint8_t g = (pixel >> 5) & 0x3F;
    uint8_t b = pixel & 0x1F;
    r = (r << 3) | (r >> 2);
    g = (g << 2) | (g >> 4);
    b = (b << 3) | (b >> 2);
    return (uint8_t)((r + g + b) / 3);
}

static void flood_fill(uint8_t *mask, int width, int height, int x, int y,
                       int *min_x, int *min_y, int *max_x, int *max_y, int *count)
{
    int stack[240 * 240 * 2];
    int sp = 0;
    stack[sp++] = x;
    stack[sp++] = y;

    while (sp > 0) {
        int cy = stack[--sp];
        int cx = stack[--sp];
        int idx = cy * width + cx;
        if (cx < 0 || cx >= width || cy < 0 || cy >= height || mask[idx] != 1)
            continue;

        mask[idx] = 2;
        (*count)++;
        if (cx < *min_x) *min_x = cx;
        if (cx > *max_x) *max_x = cx;
        if (cy < *min_y) *min_y = cy;
        if (cy > *max_y) *max_y = cy;

        stack[sp++] = cx + 1; stack[sp++] = cy;
        stack[sp++] = cx - 1; stack[sp++] = cy;
        stack[sp++] = cx;     stack[sp++] = cy + 1;
        stack[sp++] = cx;     stack[sp++] = cy - 1;
    }
}

static void extract_feature(uint8_t *mask, int width, int height,
                            int min_x, int min_y, int max_x, int max_y,
                            float *feature)
{
    int digit_w = max_x - min_x + 1;
    int digit_h = max_y - min_y + 1;

    int cell_w = digit_w / GRID_SIZE;
    int cell_h = digit_h / GRID_SIZE;
    if (cell_w < 1) cell_w = 1;
    if (cell_h < 1) cell_h = 1;

    for (int i = 0; i < FEATURE_DIM; i++)
        feature[i] = 0.0f;

    for (int cy = min_y; cy <= max_y; cy++) {
        for (int cx = min_x; cx <= max_x; cx++) {
            if (mask[cy * width + cx] == 2) {
                int gx = (cx - min_x) / cell_w;
                int gy = (cy - min_y) / cell_h;
                if (gx >= GRID_SIZE) gx = GRID_SIZE - 1;
                if (gy >= GRID_SIZE) gy = GRID_SIZE - 1;
                feature[gy * GRID_SIZE + gx] += 1.0f;
            }
        }
    }

    for (int i = 0; i < FEATURE_DIM; i++) {
        feature[i] = feature[i] / (float)(cell_w * cell_h);
        if (feature[i] > 1.0f) feature[i] = 1.0f;
    }
}

static int match_digit(float *feature, float *best_dist)
{
    int best_digit = 255;
    float min_dist = 1e9f;

    for (int d = 0; d < 10; d++) {
        float dist = 0.0f;
        for (int i = 0; i < FEATURE_DIM; i++) {
            float diff = feature[i] - digit_templates[d][i];
            dist += diff * diff;
        }
        dist = sqrtf(dist);
        if (dist < min_dist) {
            min_dist = dist;
            best_digit = d;
        }
    }

    *best_dist = min_dist;
    return best_digit;
}

static void draw_rect(uint16_t *img, int width, int height,
                      int x0, int y0, int x1, int y1, uint16_t color)
{
    for (int x = x0; x <= x1; x++) {
        if (x >= 0 && x < width && y0 >= 0 && y0 < height)
            img[y0 * width + x] = color;
        if (x >= 0 && x < width && y1 >= 0 && y1 < height)
            img[y1 * width + x] = color;
    }
    for (int y = y0; y <= y1; y++) {
        if (x0 >= 0 && x0 < width && y >= 0 && y < height)
            img[y * width + x0] = color;
        if (x1 >= 0 && x1 < width && y >= 0 && y < height)
            img[y * width + x1] = color;
    }
}

static void task_process_handler(void *arg)
{
    camera_fb_t *frame = NULL;
    uint8_t *gray_mask = NULL;

    while (true) {
        if (xQueueReceive(xQueueFrameI, &frame, portMAX_DELAY)) {
            int w = frame->width;
            int h = frame->height;
            uint16_t *img = (uint16_t *)frame->buf;

            if (!gray_mask) {
                gray_mask = (uint8_t *)malloc(w * h);
            }
            if (!gray_mask) {
                ESP_LOGE(TAG, "mask malloc failed");
                goto next_frame;
            }

            /* 1. 灰度化 + 阈值分割 */
            for (int i = 0; i < w * h; i++) {
                uint8_t gray = rgb565_to_gray(img[i]);
                gray_mask[i] = (gray < THRESHOLD) ? 1 : 0;
            }

            /* 2. 连通域分析，找最大连通域 */
            int best_count = 0;
            int best_min_x = 0, best_min_y = 0, best_max_x = 0, best_max_y = 0;
            int found = 0;

            for (int y = 0; y < h; y++) {
                for (int x = 0; x < w; x++) {
                    int idx = y * w + x;
                    if (gray_mask[idx] == 1) {
                        int min_x = x, min_y = y, max_x = x, max_y = y, count = 0;
                        flood_fill(gray_mask, w, h, x, y,
                                   &min_x, &min_y, &max_x, &max_y, &count);
                        if (count > best_count && count >= MIN_DIGIT_AREA && count <= MAX_DIGIT_AREA) {
                            best_count = count;
                            best_min_x = min_x;
                            best_min_y = min_y;
                            best_max_x = max_x;
                            best_max_y = max_y;
                            found = 1;
                        }
                    }
                }
            }

            if (found) {
                /* 3. 提取 7x7 特征 */
                float feature[FEATURE_DIM];
                extract_feature(gray_mask, w, h, best_min_x, best_min_y,
                                best_max_x, best_max_y, feature);

                /* 4. 模板匹配 */
                float dist = 0.0f;
                int digit = match_digit(feature, &dist);

                /* 5. 计算置信度：距离越小置信度越高 */
                float confidence = 0.0f;
                if (dist < 0.1f) confidence = 100.0f;
                else if (dist > 5.0f) confidence = 0.0f;
                else confidence = (1.0f - (dist - 0.1f) / 4.9f) * 100.0f;

                int cx = (best_min_x + best_max_x) / 2;
                int cy = (best_min_y + best_max_y) / 2;

                detect_result.digit = (uint8_t)digit;
                detect_result.confidence = (uint8_t)confidence;
                detect_result.center_x = (uint8_t)cx;
                detect_result.center_y = (uint8_t)cy;

                /* 在图像上画框 */
                draw_rect(img, w, h, best_min_x, best_min_y, best_max_x, best_max_y, 0xF800);

                ESP_LOGI(TAG, "Digit: %d, Confidence: %d, Center: (%d, %d), Area: %d",
                         digit, (int)confidence, cx, cy, best_count);
            } else {
                detect_result.digit = 255;
                detect_result.confidence = 0;
                detect_result.center_x = 0;
                detect_result.center_y = 0;
            }

        next_frame:
            if (xQueueFrameO) {
                xQueueSend(xQueueFrameO, &frame, portMAX_DELAY);
            } else if (gReturnFB) {
                esp_camera_fb_return(frame);
            } else {
                free(frame);
            }
            if (xQueueResult) {
                xQueueSend(xQueueResult, &detect_result, portMAX_DELAY);
            }
        }
    }
}

void register_digit_detection(const QueueHandle_t frame_i,
                              const QueueHandle_t event,
                              const QueueHandle_t result,
                              const QueueHandle_t frame_o,
                              const bool camera_fb_return)
{
    xQueueFrameI = frame_i;
    xQueueFrameO = frame_o;
    xQueueEvent = event;
    xQueueResult = result;
    gReturnFB = camera_fb_return;

    memset(&detect_result, 0, sizeof(detect_result));
    xTaskCreatePinnedToCore(task_process_handler, TAG, 6 * 1024, NULL, 5, NULL, 1);
}
