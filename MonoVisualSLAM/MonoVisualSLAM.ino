#include "camera_setting.h"
#include "slam_core.hpp"
#include "iic_data_send.hpp"

static QueueHandle_t xQueueAIFrame = NULL;
static QueueHandle_t xQueueResult = NULL;

void setup() 
{
  /* 创建图像传输队列 */
  xQueueAIFrame = xQueueCreate(2, sizeof(camera_fb_t *)); 
  /* 创建SLAM结果数据队列 */
  xQueueResult = xQueueCreate(2, sizeof(slam_result_t *));

  /* 注册摄像头处理任务，使用灰度格式 240x240 */
  register_camera(PIXFORMAT_GRAYSCALE, FRAMESIZE_240X240, 4, xQueueAIFrame);
  /* 注册单目视觉SLAM核心任务 */
  register_mono_slam(xQueueAIFrame, NULL, xQueueResult, NULL, true);
  /* 注册IIC数据传输任务 */
  register_iic_data_send(xQueueResult, NULL);
}

void loop() 
{
  
}
