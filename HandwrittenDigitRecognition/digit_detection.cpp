#include "digit_detection.hpp"
#include "esp_log.h"
#include "esp_camera.h"
#include "mnist_weights.h"
#include <string.h>
#include <math.h>
#include <stdlib.h>

#define TAG "digit_detection"

/* 图像预处理参数 */
#define THRESHOLD 110            /* 灰度二值化阈值，背景亮、字暗 */
#define MIN_DIGIT_AREA 200       /* 数字最小像素数 */
#define MAX_DIGIT_AREA 18000     /* 数字最大像素数 */
#define MNIST_SIZE 28            /* MNIST 输入尺寸 */

/* 静态分配推理缓冲区（避免在任务栈上占用过大空间） */
static float g_input[784];
static float g_hidden[128];
static float g_output[10];

static QueueHandle_t xQueueFrameI = NULL;
static QueueHandle_t xQueueEvent = NULL;
static QueueHandle_t xQueueFrameO = NULL;
static QueueHandle_t xQueueResult = NULL;
static bool gReturnFB = true;

static digit_detection_result_t detect_result;

/* RGB565 -> 灰度 -> 0/1 二值掩码 */
static inline uint8_t rgb565_to_gray(uint16_t pixel)
{
    uint8_t r = (pixel >> 11) & 0x1F;
    uint8_t g = (pixel >> 5)  & 0x3F;
    uint8_t b = pixel & 0x1F;
    r = (r << 3) | (r >> 2);
    g = (g << 2) | (g >> 4);
    b = (b << 3) | (b >> 2);
    return (uint8_t)((r * 299 + g * 587 + b * 114) / 1000);
}

/* 4-方向泛洪填充，返回连通区域像素数和包围盒 */
typedef struct {
    int min_x, min_y, max_x, max_y, count;
} bbox_t;

static void flood_fill(uint8_t *mask, int width, int height, int x, int y, bbox_t *bb)
{
    /* 使用静态数组作为栈，避免 malloc/free。240x240=57600 像素，最坏需要该大小的栈 */
    static int stack_x[57600];
    static int stack_y[57600];
    int sp = 0;
    stack_x[sp] = x; stack_y[sp] = y; sp++;

    bb->min_x = bb->max_x = x;
    bb->min_y = bb->max_y = y;
    bb->count = 0;

    while (sp > 0) {
        sp--;
        int cx = stack_x[sp];
        int cy = stack_y[sp];
        int idx = cy * width + cx;
        if (cx < 0 || cx >= width || cy < 0 || cy >= height) continue;
        if (mask[idx] != 1) continue;
        mask[idx] = 2;
        bb->count++;
        if (cx < bb->min_x) bb->min_x = cx;
        if (cx > bb->max_x) bb->max_x = cx;
        if (cy < bb->min_y) bb->min_y = cy;
        if (cy > bb->max_y) bb->max_y = cy;

        if (sp + 8 < 57600) {
            stack_x[sp] = cx + 1; stack_y[sp] = cy; sp++;
            stack_x[sp] = cx - 1; stack_y[sp] = cy; sp++;
            stack_x[sp] = cx;     stack_y[sp] = cy + 1; sp++;
            stack_x[sp] = cx;     stack_y[sp] = cy - 1; sp++;
        }
    }
}

/* 在 240x240 灰度二值图上找到最大连通域包围盒 */
static int find_digit_bbox(uint8_t *mask, int w, int h, bbox_t *out)
{
    int best_count = 0;
    bbox_t best_bb = {0, 0, 0, 0, 0};
    int found = 0;

    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            if (mask[y * w + x] == 1) {
                bbox_t bb;
                flood_fill(mask, w, h, x, y, &bb);
                /* 过滤太小/太大区域，且宽高比合理 */
                if (bb.count >= MIN_DIGIT_AREA && bb.count <= MAX_DIGIT_AREA) {
                    int bw = bb.max_x - bb.min_x + 1;
                    int bh = bb.max_y - bb.min_y + 1;
                    if (bw >= 16 && bh >= 16 && bw <= 200 && bh <= 200) {
                        if (bb.count > best_count) {
                            best_count = bb.count;
                            best_bb = bb;
                            found = 1;
                        }
                    }
                }
            }
        }
    }
    if (found) *out = best_bb;
    return found;
}

/* 将裁剪出的数字区域缩放到 28x28，居中填充，输出到 g_input[784] */
/* MNIST 风格：白底黑字 -> 我们的模型是黑底白字训练，反转一下 */
static void crop_and_resize_to_mnist(uint8_t *mask, int w, int h, bbox_t *bb, float *out784)
{
    int bw = bb->max_x - bb->min_x + 1;
    int bh = bb->max_y - bb->min_y + 1;
    /* 保留宽高比，按短边缩放到 20，留出 padding 8 像素 */
    int target = 20;
    int scale_w, scale_h, crop_w, crop_h;
    if (bw >= bh) {
        scale_w = target;
        scale_h = (int)((float)bh * target / bw);
        crop_w = bw;
        crop_h = bh;
    } else {
        scale_h = target;
        scale_w = (int)((float)bw * target / bh);
        crop_w = bw;
        crop_h = bh;
    }
    if (scale_w < 1) scale_w = 1;
    if (scale_h < 1) scale_h = 1;

    /* 计算居中放置位置 */
    int off_x = (MNIST_SIZE - scale_w) / 2;
    int off_y = (MNIST_SIZE - scale_h) / 2;

    /* 初始化 28x28 全 0（黑） */
    for (int i = 0; i < 784; i++) out784[i] = 0.0f;

    /* 最近邻采样 */
    for (int sy = 0; sy < scale_h; sy++) {
        int src_y = bb->min_y + (int)((float)sy * crop_h / scale_h);
        for (int sx = 0; sx < scale_w; sx++) {
            int src_x = bb->min_x + (int)((float)sx * crop_w / scale_w);
            /* 在 mask 上，2 表示前景（数字），0 表示背景 */
            if (mask[src_y * w + src_x] == 2) {
                int dy = off_y + sy;
                int dx = off_x + sx;
                if (dx >= 0 && dx < 28 && dy >= 0 && dy < 28) {
                    /* MNIST 风格：黑底白字 -> 设为 1.0 */
                    out784[dy * 28 + dx] = 1.0f;
                }
            }
        }
    }
}

/* 神经网络前向推理：input(784) -> hidden(128) -> output(10) */
/* 权重是 int8 量化的，需要反量化到 float */
static int mnist_forward(const float *input, float *hidden, float *output)
{
    /* 隐藏层: hidden[i] = ReLU( sum_j(W1[i][j] * scale_W1 * input[j]) + b1[i] * scale_b1 ) */
    for (int i = 0; i < MNIST_HIDDEN_DIM; i++) {
        int32_t acc = 0;
        for (int j = 0; j < MNIST_INPUT_DIM; j++) {
            /* input 是 0/1，乘法可省，直接累加 W1[i][j] */
            if (input[j] > 0.5f) {
                acc += (int32_t)W1[i * MNIST_INPUT_DIM + j];
            }
        }
        /* 反量化: real = acc * scale_W1 + b1[i] * scale_b1 */
        float h = (float)acc * SCALE_W1 + (float)b1[i] * SCALE_B1;
        /* ReLU */
        hidden[i] = h > 0.0f ? h : 0.0f;
    }

    /* 输出层: output[k] = sum_i(W2[k][i] * scale_W2 * hidden[i]) + b2[k] * scale_b2 */
    for (int k = 0; k < MNIST_OUTPUT_DIM; k++) {
        int32_t acc = 0;
        for (int i = 0; i < MNIST_HIDDEN_DIM; i++) {
            if (hidden[i] > 0.0f) {
                acc += (int32_t)W2[k * MNIST_HIDDEN_DIM + i];
            }
        }
        output[k] = (float)acc * SCALE_W2 + (float)b2[k] * SCALE_B2;
    }

    /* argmax */
    int best_k = 0;
    float best_v = output[0];
    for (int k = 1; k < MNIST_OUTPUT_DIM; k++) {
        if (output[k] > best_v) {
            best_v = output[k];
            best_k = k;
        }
    }
    return best_k;
}

/* 在 RGB565 图像上画矩形框 */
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
    /* 在 PSRAM 上分配灰度掩码（57600 字节） */
    uint8_t *gray_mask = (uint8_t *)heap_caps_malloc(240 * 240, MALLOC_CAP_SPIRAM);
    if (!gray_mask) {
        gray_mask = (uint8_t *)malloc(240 * 240);
    }
    if (!gray_mask) {
        ESP_LOGE(TAG, "mask malloc failed");
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "MNIST model loaded: input=%d, hidden=%d, output=%d, test_acc=%.2f%%",
             MNIST_INPUT_DIM, MNIST_HIDDEN_DIM, MNIST_OUTPUT_DIM,
             MNIST_TEST_ACCURACY * 100.0f);

    while (true) {
        if (xQueueReceive(xQueueFrameI, &frame, portMAX_DELAY)) {
            int w = frame->width;
            int h = frame->height;
            uint16_t *img = (uint16_t *)frame->buf;

            /* 1. 灰度化 + 二值化（白底黑字 -> 阈值分割） */
            for (int i = 0; i < w * h; i++) {
                uint8_t gray = rgb565_to_gray(img[i]);
                /* 数字笔画灰度通常 < 110，背景接近 255 */
                gray_mask[i] = (gray < THRESHOLD) ? 1 : 0;
            }

            /* 2. 连通域分析，找最大数字区域 */
            bbox_t bb;
            int found = find_digit_bbox(gray_mask, w, h, &bb);

            if (found) {
                /* 3. 裁剪并缩放到 28x28 输入 */
                crop_and_resize_to_mnist(gray_mask, w, h, &bb, g_input);

                /* 4. 神经网络前向推理 */
                int digit = mnist_forward(g_input, g_hidden, g_output);

                /* 5. 计算置信度（softmax 风格） */
                float max_logit = g_output[0];
                for (int k = 1; k < 10; k++) {
                    if (g_output[k] > max_logit) max_logit = g_output[k];
                }
                float sum_exp = 0.0f;
                for (int k = 0; k < 10; k++) {
                    sum_exp += expf(g_output[k] - max_logit);
                }
                float prob = expf(g_output[digit] - max_logit) / sum_exp;
                int confidence = (int)(prob * 100.0f + 0.5f);
                if (confidence > 100) confidence = 100;

                int cx = (bb.min_x + bb.max_x) / 2;
                int cy = (bb.min_y + bb.max_y) / 2;

                detect_result.digit = (uint8_t)digit;
                detect_result.confidence = (uint8_t)confidence;
                detect_result.center_x = (uint8_t)cx;
                detect_result.center_y = (uint8_t)cy;

                /* 在图像上画框 */
                draw_rect(img, w, h, bb.min_x, bb.min_y, bb.max_x, bb.max_y, 0xF800);

                ESP_LOGI(TAG, "Digit: %d, Conf: %d%%, Center: (%d, %d), Area: %d",
                         digit, confidence, cx, cy, bb.count);
            } else {
                detect_result.digit = 255;
                detect_result.confidence = 0;
                detect_result.center_x = 0;
                detect_result.center_y = 0;
            }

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
    /* 任务栈需要大一些：int8 权重 ~100KB 是 const 全局不占栈，但中间计算数组 922 个 float 约 3.7KB */
    xTaskCreatePinnedToCore(task_process_handler, TAG, 8 * 1024, NULL, 5, NULL, 1);
}
