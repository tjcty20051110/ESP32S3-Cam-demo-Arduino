#include "slam_core.hpp"
#include "esp_log.h"
#include "esp_camera.h"
#include <string.h>
#include <math.h>

#define SLAM_TAG "mono_slam"

#define MAX_CORNERS         80
#define MAX_MAP_POINTS      50
#define CORNER_WIN          7
#define SEARCH_RADIUS       8
#define CORNER_THRESHOLD    500.0f
#define MIN_TRACK_DIST      2.0f
#define FIXED_DEPTH         1.0f

static QueueHandle_t xQueueFrameI = NULL;
static QueueHandle_t xQueueEvent = NULL;
static QueueHandle_t xQueueFrameO = NULL;
static QueueHandle_t xQueueResult = NULL;
static bool gReturnFB = true;

static uint8_t prev_frame[240 * 240];
static uint8_t curr_frame[240 * 240];
static bool has_prev_frame = false;

static slam_corner_t prev_corners[MAX_CORNERS];
static slam_corner_t curr_corners[MAX_CORNERS];
static int prev_corner_count = 0;
static int curr_corner_count = 0;

static map_point_t map_points[MAX_MAP_POINTS];
static int map_point_count = 0;

static slam_result_t slam_result;

static float camera_dx = 0.0f;
static float camera_dy = 0.0f;

static inline uint8_t get_pixel(const uint8_t *img, int x, int y)
{
    if (x < 0) x = 0;
    if (x >= 240) x = 239;
    if (y < 0) y = 0;
    if (y >= 240) y = 239;
    return img[y * 240 + x];
}

static inline float compute_shi_tomasi(const uint8_t *img, int x, int y)
{
    float ix2 = 0, iy2 = 0, ixy = 0;
    for (int dy = -1; dy <= 1; dy++) {
        for (int dx = -1; dx <= 1; dx++) {
            int px = x + dx;
            int py = y + dy;
            if (px <= 0 || px >= 239 || py <= 0 || py >= 239) continue;
            float gx = (float)(get_pixel(img, px + 1, py) - get_pixel(img, px - 1, py)) * 0.5f;
            float gy = (float)(get_pixel(img, px, py + 1) - get_pixel(img, px, py - 1)) * 0.5f;
            ix2 += gx * gx;
            iy2 += gy * gy;
            ixy += gx * gy;
        }
    }
    float det = ix2 * iy2 - ixy * ixy;
    float trace = ix2 + iy2;
    float response = det - 0.04f * trace * trace;
    return response;
}

static void detect_corners(const uint8_t *img, slam_corner_t *corners, int *count)
{
    *count = 0;
    float responses[240 * 240];
    memset(responses, 0, sizeof(responses));

    for (int y = 4; y < 236; y += 2) {
        for (int x = 4; x < 236; x += 2) {
            float r = compute_shi_tomasi(img, x, y);
            if (r > CORNER_THRESHOLD) {
                responses[y * 240 + x] = r;
            }
        }
    }

    for (int y = 4; y < 236 && *count < MAX_CORNERS; y += 2) {
        for (int x = 4; x < 236 && *count < MAX_CORNERS; x += 2) {
            float r = responses[y * 240 + x];
            if (r < CORNER_THRESHOLD) continue;
            bool is_max = true;
            for (int dy = -2; dy <= 2 && is_max; dy++) {
                for (int dx = -2; dx <= 2 && is_max; dx++) {
                    if (dx == 0 && dy == 0) continue;
                    int nx = x + dx;
                    int ny = y + dy;
                    if (nx >= 4 && nx < 236 && ny >= 4 && ny < 236) {
                        if (responses[ny * 240 + nx] > r) {
                            is_max = false;
                        }
                    }
                }
            }
            if (is_max) {
                corners[*count].x = x;
                corners[*count].y = y;
                corners[*count].id = -1;
                (*count)++;
            }
        }
    }
}

static float ssd_patch(const uint8_t *img1, int x1, int y1,
                         const uint8_t *img2, int x2, int y2,
                         int win)
{
    float sum = 0;
    for (int dy = -win; dy <= win; dy++) {
        for (int dx = -win; dx <= win; dx++) {
            float d = (float)get_pixel(img1, x1 + dx, y1 + dy) - (float)get_pixel(img2, x2 + dx, y2 + dy);
            sum += d * d;
        }
    }
    return sum;
}

static void track_corners_lk(const uint8_t *prev_img, const slam_corner_t *prev_c, int prev_n,
                              const uint8_t *curr_img, slam_corner_t *curr_c, int *curr_n)
{
    *curr_n = 0;
    for (int i = 0; i < prev_n; i++) {
        int best_x = prev_c[i].x;
        int best_y = prev_c[i].y;
        float best_ssd = 1e10f;

        for (int dy = -SEARCH_RADIUS; dy <= SEARCH_RADIUS; dy++) {
            for (int dx = -SEARCH_RADIUS; dx <= SEARCH_RADIUS; dx++) {
                int cx = prev_c[i].x + dx;
                int cy = prev_c[i].y + dy;
                if (cx < CORNER_WIN || cx >= 240 - CORNER_WIN || cy < CORNER_WIN || cy >= 240 - CORNER_WIN)
                    continue;
                float s = ssd_patch(prev_img, prev_c[i].x, prev_c[i].y, curr_img, cx, cy, CORNER_WIN);
                if (s < best_ssd) {
                    best_ssd = s;
                    best_x = cx;
                    best_y = cy;
                }
            }
        }

        float dist = sqrtf((float)((best_x - prev_c[i].x) * (best_x - prev_c[i].x) +
                                    (best_y - prev_c[i].y) * (best_y - prev_c[i].y)));
        if (dist >= MIN_TRACK_DIST && best_ssd < 500000.0f) {
            curr_c[*curr_n].x = best_x;
            curr_c[*curr_n].y = best_y;
            curr_c[*curr_n].id = prev_c[i].id;
            (*curr_n)++;
        }
    }
}

static void estimate_motion(const slam_corner_t *prev_c, const slam_corner_t *curr_c, int n,
                             float *dx, float *dy)
{
    if (n < 3) {
        *dx = 0;
        *dy = 0;
        return;
    }
    float sum_dx = 0, sum_dy = 0;
    int valid = 0;
    for (int i = 0; i < n; i++) {
        float dxi = (float)(curr_c[i].x - prev_c[i].x);
        float dyi = (float)(curr_c[i].y - prev_c[i].y);
        if (fabsf(dxi) < 20.0f && fabsf(dyi) < 20.0f) {
            sum_dx += dxi;
            sum_dy += dyi;
            valid++;
        }
    }
    if (valid > 0) {
        *dx = sum_dx / valid;
        *dy = sum_dy / valid;
    } else {
        *dx = 0;
        *dy = 0;
    }
}

static void update_map_points(const slam_corner_t *curr_c, int n, float dx, float dy)
{
    for (int i = 0; i < n; i++) {
        int id = curr_c[i].id;
        if (id >= 0 && id < MAX_MAP_POINTS) {
            map_points[id].obs_count++;
            map_points[id].wx += dx * 0.01f;
            map_points[id].wy += dy * 0.01f;
        }
    }

    for (int i = 0; i < n; i++) {
        if (curr_c[i].id < 0) {
            for (int j = 0; j < MAX_MAP_POINTS; j++) {
                if (map_points[j].obs_count == 0) {
                    map_points[j].wx = (float)curr_c[i].x * 0.01f;
                    map_points[j].wy = (float)curr_c[i].y * 0.01f;
                    map_points[j].wz = FIXED_DEPTH;
                    map_points[j].obs_count = 1;
                    curr_c[i].id = j;
                    break;
                }
            }
        }
    }

    map_point_count = 0;
    for (int i = 0; i < MAX_MAP_POINTS; i++) {
        if (map_points[i].obs_count > 0) {
            map_point_count++;
        }
    }
}

static void process_slam_frame(camera_fb_t *frame)
{
    if (frame->width != 240 || frame->height != 240 || frame->format != PIXFORMAT_GRAYSCALE) {
        ESP_LOGE(SLAM_TAG, "Unexpected frame format: %dx%d fmt=%d", frame->width, frame->height, frame->format);
        return;
    }

    memcpy(curr_frame, frame->buf, 240 * 240);

    detect_corners(curr_frame, curr_corners, &curr_corner_count);

    int tracked_count = 0;
    if (has_prev_frame && prev_corner_count > 0) {
        slam_corner_t tracked[MAX_CORNERS];
        track_corners_lk(prev_frame, prev_corners, prev_corner_count,
                         curr_frame, tracked, &tracked_count);

        for (int i = 0; i < tracked_count; i++) {
            curr_corners[i] = tracked[i];
        }
        curr_corner_count = tracked_count;

        float dx, dy;
        estimate_motion(prev_corners, curr_corners, tracked_count, &dx, &dy);
        camera_dx = dx;
        camera_dy = dy;

        update_map_points(curr_corners, curr_corner_count, camera_dx, camera_dy);
    } else {
        for (int i = 0; i < curr_corner_count; i++) {
            curr_corners[i].id = -1;
        }
        camera_dx = 0;
        camera_dy = 0;
    }

    memcpy(prev_frame, curr_frame, 240 * 240);
    memcpy(prev_corners, curr_corners, sizeof(curr_corners));
    prev_corner_count = curr_corner_count;
    has_prev_frame = true;

    slam_result.feature_count = (uint8_t)curr_corner_count;
    slam_result.tracked_count = (uint8_t)tracked_count;
    slam_result.map_point_count = (uint8_t)map_point_count;
    slam_result.dx = (int16_t)(camera_dx * 100.0f);
    slam_result.dy = (int16_t)(camera_dy * 100.0f);

    ESP_LOGI(SLAM_TAG, "features=%d tracked=%d map=%d dx=%.2f dy=%.2f",
             curr_corner_count, tracked_count, map_point_count, camera_dx, camera_dy);
}

static void task_process_handler(void *arg)
{
    camera_fb_t *frame = NULL;

    while (true)
    {
        if (xQueueReceive(xQueueFrameI, &frame, portMAX_DELAY))
        {
            process_slam_frame(frame);
        }
        if (xQueueFrameO)
        {
            xQueueSend(xQueueFrameO, &frame, portMAX_DELAY);
        }
        else if (gReturnFB)
        {
            esp_camera_fb_return(frame);
        }
        else
        {
            free(frame);
        }
        if (xQueueResult)
        {
            xQueueSend(xQueueResult, &slam_result, portMAX_DELAY);
        }
    }
}

void register_mono_slam(const QueueHandle_t frame_i,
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

    memset(prev_frame, 0, sizeof(prev_frame));
    memset(curr_frame, 0, sizeof(curr_frame));
    memset(prev_corners, 0, sizeof(prev_corners));
    memset(curr_corners, 0, sizeof(curr_corners));
    memset(map_points, 0, sizeof(map_points));
    has_prev_frame = false;
    prev_corner_count = 0;
    curr_corner_count = 0;
    map_point_count = 0;
    camera_dx = 0;
    camera_dy = 0;

    xTaskCreatePinnedToCore(task_process_handler, SLAM_TAG, 8 * 1024, NULL, 5, NULL, 1);
}
