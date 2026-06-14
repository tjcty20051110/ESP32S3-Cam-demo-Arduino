#include "gesture_detection.hpp"
#include "esp_log.h"
#include "esp_camera.h"
#include <string.h>
#include <math.h>

static const char *TAG = "gesture_detection";

static QueueHandle_t xQueueFrameI = NULL;
static QueueHandle_t xQueueEvent  = NULL;
static QueueHandle_t xQueueFrameO = NULL;
static QueueHandle_t xQueueResult = NULL;

static bool gReturnFB = true;
static gesture_data_t gesture_result;

/* 肤色分割阈值（RGB565 简化判断）
 * RGB565: R 占 5bit (bit[11..15]), G 占 6bit (bit[5..10]), B 占 5bit (bit[0..4])
 * 肤色大致特征：R 较高、G 中等、B 较低
 */
#define SKIN_R_MIN  80
#define SKIN_G_MIN  40
#define SKIN_B_MIN  20
#define SKIN_R_G_DIFF_MIN  10
#define SKIN_G_B_DIFF_MIN  5
#define SKIN_R_B_DIFF_MIN  15

/* 最小肤色面积阈值，过滤噪声 */
#define MIN_SKIN_AREA  200

/* 最大肤色面积阈值，排除背景干扰 */
#define MAX_SKIN_AREA  40000

/* 射线法参数：从手掌中心向外发射的射线数量 */
#define NUM_RAYS  36

/* 射线最大长度（像素） */
#define MAX_RAY_LEN  100

/* 手指计数判定：相邻射线在肤色/非肤色之间切换的次数 */
#define FINGER_THRESHOLD_LOW   2
#define FINGER_THRESHOLD_HIGH  4

/* 从 RGB565 提取 R、G、B（0-255 范围） */
static inline void rgb565_to_rgb(uint16_t pixel, uint8_t *r, uint8_t *g, uint8_t *b)
{
    *r = (uint8_t)((pixel >> 11) & 0x1F) << 3;
    *g = (uint8_t)((pixel >> 5)  & 0x3F) << 2;
    *b = (uint8_t)(pixel         & 0x1F) << 3;
}

/* 肤色判断 */
static inline bool is_skin_color(uint16_t pixel)
{
    uint8_t r, g, b;
    rgb565_to_rgb(pixel, &r, &g, &b);

    if (r < SKIN_R_MIN) return false;
    if (g < SKIN_G_MIN) return false;
    if (b < SKIN_B_MIN) return false;
    if ((r - g) < SKIN_R_G_DIFF_MIN) return false;
    if ((g - b) < SKIN_G_B_DIFF_MIN) return false;
    if ((r - b) < SKIN_R_B_DIFF_MIN) return false;

    return true;
}

/* 简单的 BFS 连通域分析，找到最大肤色区域
 * 返回面积、中心坐标、边界框
 */
static int find_largest_skin_region(uint16_t *image_ptr, int height, int width,
                                    int *out_cx, int *out_cy, int *out_area,
                                    int *out_left, int *out_top,
                                    int *out_right, int *out_bottom)
{
    /* 使用静态标记数组，避免动态分配大内存
     * 240x240 = 57600，在栈上分配可能过大，使用 PSRAM 或静态分配
     */
    static uint8_t visited[240 * 240];
    memset(visited, 0, height * width);

    int max_area = 0;
    int best_cx = 0, best_cy = 0;
    int best_l = 0, best_t = 0, best_r = 0, best_b = 0;

    /* 简单的队列（数组模拟），用于 BFS */
    static int queue_x[240 * 240];
    static int queue_y[240 * 240];

    for (int y = 2; y < height - 2; ++y)
    {
        for (int x = 2; x < width - 2; ++x)
        {
            int idx = y * width + x;
            if (visited[idx]) continue;
            if (!is_skin_color(image_ptr[idx]))
            {
                visited[idx] = 1;
                continue;
            }

            /* 开始 BFS */
            int q_head = 0, q_tail = 0;
            queue_x[q_tail] = x;
            queue_y[q_tail] = y;
            q_tail++;
            visited[idx] = 1;

            int area = 0;
            long long sum_x = 0, sum_y = 0;
            int l = x, t = y, r = x, b = y;

            while (q_head < q_tail)
            {
                int cx = queue_x[q_head];
                int cy = queue_y[q_head];
                q_head++;

                area++;
                sum_x += cx;
                sum_y += cy;

                if (cx < l) l = cx;
                if (cx > r) r = cx;
                if (cy < t) t = cy;
                if (cy > b) b = cy;

                /* 4 连通扩展 */
                const int dx[4] = {-1, 1, 0, 0};
                const int dy[4] = {0, 0, -1, 1};
                for (int dir = 0; dir < 4; ++dir)
                {
                    int nx = cx + dx[dir];
                    int ny = cy + dy[dir];
                    if (nx < 0 || nx >= width || ny < 0 || ny >= height) continue;
                    int nidx = ny * width + nx;
                    if (visited[nidx]) continue;
                    if (is_skin_color(image_ptr[nidx]))
                    {
                        visited[nidx] = 1;
                        queue_x[q_tail] = nx;
                        queue_y[q_tail] = ny;
                        q_tail++;
                    }
                    else
                    {
                        visited[nidx] = 1;
                    }
                }
            }

            if (area > max_area && area >= MIN_SKIN_AREA && area <= MAX_SKIN_AREA)
            {
                max_area = area;
                best_cx = (int)(sum_x / area);
                best_cy = (int)(sum_y / area);
                best_l = l;
                best_t = t;
                best_r = r;
                best_b = b;
            }
        }
    }

    *out_cx   = best_cx;
    *out_cy   = best_cy;
    *out_area = max_area;
    *out_left = best_l;
    *out_top  = best_t;
    *out_right= best_r;
    *out_bottom= best_b;

    return max_area;
}

/* 从手掌中心向外做多条射线，统计射线与肤色区域边界的交点变化次数
 * 估算手指数量
 */
static int count_fingers_by_rays(uint16_t *image_ptr, int height, int width,
                                 int cx, int cy, int left, int top, int right, int bottom)
{
    if (cx <= 0 || cy <= 0 || cx >= width - 1 || cy >= height - 1)
        return 0;

    /* 计算手掌中心到边界的平均距离作为射线起始参考 */
    int max_radius = (int)(fmin(width, height) * 0.45f);
    if (max_radius > MAX_RAY_LEN) max_radius = MAX_RAY_LEN;
    if (max_radius < 20) max_radius = 20;

    int finger_count = 0;
    int prev_in_skin = 0;
    int transition_count = 0;

    /* 沿圆周方向采样 */
    for (int i = 0; i < NUM_RAYS; ++i)
    {
        float angle = (2.0f * M_PI * i) / NUM_RAYS;
        float dx = cosf(angle);
        float dy = sinf(angle);

        int in_skin = 0;
        /* 从中心向外走，找到第一个非肤色点 */
        for (int r = 5; r < max_radius; ++r)
        {
            int px = cx + (int)(dx * r);
            int py = cy + (int)(dy * r);
            if (px < 0 || px >= width || py < 0 || py >= height)
            {
                in_skin = 0;
                break;
            }
            if (!is_skin_color(image_ptr[py * width + px]))
            {
                in_skin = 0;
                break;
            }
            /* 如果走到最大半径还是肤色，说明是手掌主体 */
            if (r == max_radius - 1)
            {
                in_skin = 1;
            }
        }

        /* 如果在小半径内都是肤色，说明这个方向是手掌主体，不算手指 */
        /* 检测从肤色到非肤色的过渡（手指尖到背景） */
        if (prev_in_skin == 1 && in_skin == 0)
        {
            transition_count++;
        }
        prev_in_skin = in_skin;
    }

    /* 过渡次数 / 2 约等于手指数量（因为每个手指有两个边缘过渡）
     * 实际上从中心向外，每个手指产生一次"肤色->非肤色"的过渡
     */
    finger_count = transition_count;

    /* 平滑：如果过渡次数为 0，可能是握拳 */
    if (finger_count == 0)
    {
        /* 额外检查：看中心周围是否全是肤色 */
        int skin_around = 0;
        for (int r = 5; r < 15; ++r)
        {
            for (int a = 0; a < 8; ++a)
            {
                float angle = (2.0f * M_PI * a) / 8;
                int px = cx + (int)(cosf(angle) * r);
                int py = cy + (int)(sinf(angle) * r);
                if (px >= 0 && px < width && py >= 0 && py < height)
                {
                    if (is_skin_color(image_ptr[py * width + px])) skin_around++;
                }
            }
        }
        if (skin_around < 20) return 0; /* 几乎无肤色，无手 */
    }

    return finger_count;
}

/* 更简单的手指计数：水平扫描 + 垂直扫描峰值法 */
static int count_fingers_simple(uint16_t *image_ptr, int height, int width,
                                int cx, int cy, int left, int top, int right, int bottom)
{
    if (cx <= 0 || cy <= 0) return 0;

    /* 在手掌上半部分做水平扫描，统计肤色段数量 */
    int scan_y_start = top + (bottom - top) / 4;
    int scan_y_end   = top + (bottom - top) * 3 / 4;
    if (scan_y_start < 0) scan_y_start = 0;
    if (scan_y_end >= height) scan_y_end = height - 1;

    int max_segments = 0;
    for (int y = scan_y_start; y < scan_y_end; y += 3)
    {
        int segments = 0;
        bool in_skin = false;
        for (int x = left; x <= right; ++x)
        {
            bool skin = is_skin_color(image_ptr[y * width + x]);
            if (skin && !in_skin)
            {
                segments++;
                in_skin = true;
            }
            else if (!skin)
            {
                in_skin = false;
            }
        }
        if (segments > max_segments) max_segments = segments;
    }

    /* 在手掌左半部分做垂直扫描 */
    int scan_x_start = left + (right - left) / 4;
    int scan_x_end   = left + (right - left) * 3 / 4;
    if (scan_x_start < 0) scan_x_start = 0;
    if (scan_x_end >= width) scan_x_end = width - 1;

    int max_vsegments = 0;
    for (int x = scan_x_start; x < scan_x_end; x += 3)
    {
        int segments = 0;
        bool in_skin = false;
        for (int y = top; y <= bottom; ++y)
        {
            bool skin = is_skin_color(image_ptr[y * width + x]);
            if (skin && !in_skin)
            {
                segments++;
                in_skin = true;
            }
            else if (!skin)
            {
                in_skin = false;
            }
        }
        if (segments > max_vsegments) max_vsegments = segments;
    }

    /* 综合判断：取水平扫描和射线法的结果综合 */
    int ray_fingers = count_fingers_by_rays(image_ptr, height, width, cx, cy, left, top, right, bottom);

    /* 融合两种方法的结果 */
    int fingers = ray_fingers;
    if (max_segments >= 2 && max_segments <= 5)
    {
        fingers = (fingers + max_segments) / 2;
    }

    return fingers;
}

/* 根据手指数量判断手势 */
static uint8_t classify_gesture(int finger_count)
{
    if (finger_count <= 1)
        return GESTURE_FIST;
    else if (finger_count >= 2 && finger_count <= 3)
        return GESTURE_POINT;
    else if (finger_count >= 4)
        return GESTURE_OPEN;
    else
        return GESTURE_UNKNOWN;
}

/* 在图像上绘制检测结果（调试用） */
static void draw_gesture_result(uint16_t *image_ptr, int height, int width,
                               int left, int top, int right, int bottom,
                               int cx, int cy, uint8_t gesture)
{
    uint16_t color_box = 0x07E0;   /* 绿色 */
    uint16_t color_center = 0xF800; /* 红色 */

    /* 绘制边界框 */
    for (int x = left; x <= right; ++x)
    {
        if (top >= 0 && top < height) image_ptr[top * width + x] = color_box;
        if (bottom >= 0 && bottom < height) image_ptr[bottom * width + x] = color_box;
    }
    for (int y = top; y <= bottom; ++y)
    {
        if (left >= 0 && left < width) image_ptr[y * width + left] = color_box;
        if (right >= 0 && right < width) image_ptr[y * width + right] = color_box;
    }

    /* 绘制中心点 */
    for (int dy = -2; dy <= 2; ++dy)
    {
        for (int dx = -2; dx <= 2; ++dx)
        {
            int px = cx + dx;
            int py = cy + dy;
            if (px >= 0 && px < width && py >= 0 && py < height)
                image_ptr[py * width + px] = color_center;
        }
    }
}

static void task_process_handler(void *arg)
{
    camera_fb_t *frame = NULL;

    while (true)
    {
        if (xQueueReceive(xQueueFrameI, &frame, portMAX_DELAY))
        {
            if (frame->format != PIXFORMAT_RGB565)
            {
                ESP_LOGW(TAG, "Unsupported pixel format: %d", frame->format);
                esp_camera_fb_return(frame);
                continue;
            }

            int height = frame->height;
            int width  = frame->width;
            uint16_t *img = (uint16_t *)frame->buf;

            int cx = 0, cy = 0, area = 0;
            int left = 0, top = 0, right = 0, bottom = 0;

            area = find_largest_skin_region(img, height, width,
                                            &cx, &cy, &area,
                                            &left, &top, &right, &bottom);

            uint8_t gesture = GESTURE_UNKNOWN;
            int finger_count = 0;

            if (area >= MIN_SKIN_AREA)
            {
                finger_count = count_fingers_simple(img, height, width, cx, cy, left, top, right, bottom);
                gesture = classify_gesture(finger_count);

                /* 调试输出 */
                const char *gesture_name = "UNKNOWN";
                if (gesture == GESTURE_FIST) gesture_name = "FIST";
                else if (gesture == GESTURE_POINT) gesture_name = "POINT";
                else if (gesture == GESTURE_OPEN) gesture_name = "OPEN";

                ESP_LOGI(TAG, "Gesture: %s, Fingers: %d, Center: (%d, %d), Area: %d",
                         gesture_name, finger_count, cx, cy, area);

                /* 在图像上绘制结果（可选，调试用） */
                draw_gesture_result(img, height, width, left, top, right, bottom, cx, cy, gesture);
            }
            else
            {
                cx = 0;
                cy = 0;
                area = 0;
                gesture = GESTURE_UNKNOWN;
                finger_count = 0;
            }

            /* 填充结果 */
            gesture_result.gesture_type = gesture;
            gesture_result.center_x     = (uint16_t)cx;
            gesture_result.center_y     = (uint16_t)cy;
            gesture_result.area         = (uint16_t)(area > 65535 ? 65535 : area);

            /* 发送结果到 IIC 队列 */
            if (xQueueResult)
            {
                xQueueSend(xQueueResult, &gesture_result, portMAX_DELAY);
            }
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
    }
}

void register_gesture_detection(const QueueHandle_t frame_i,
                                const QueueHandle_t event,
                                const QueueHandle_t result,
                                const QueueHandle_t frame_o,
                                const bool camera_fb_return)
{
    xQueueFrameI = frame_i;
    xQueueFrameO = frame_o;
    xQueueEvent  = event;
    xQueueResult = result;
    gReturnFB    = camera_fb_return;

    memset(&gesture_result, 0, sizeof(gesture_result));

    xTaskCreatePinnedToCore(task_process_handler, TAG, 6 * 1024, NULL, 5, NULL, 1);
}
