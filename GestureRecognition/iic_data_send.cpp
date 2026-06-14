#include "iic_data_send.hpp"
#include "Wire.h"

#define I2C_SLAVE_ADDRESS 0x52

static QueueHandle_t xQueueResultI = NULL;
static QueueHandle_t xQueueResultO = NULL;

static const char *TAG = "iic_data_send";
static const int sdaPin = 47;
static const int sclPin = 48;
static const uint32_t i2cFrequency = 100000;

static send_gesture_data_t gesture_data;

static uint8_t rec = 0xFF;
static uint8_t send_data[7] = {0};

static void iic_receive(int len)
{
    while (Wire.available())
    {
        rec = Wire.read();
    }
}

static void iic_request()
{
    /* 组装数据包 */
    send_data[0] = gesture_data.gesture_type;
    send_data[1] = (uint8_t)((gesture_data.center_x >> 8) & 0xFF);
    send_data[2] = (uint8_t)(gesture_data.center_x & 0xFF);
    send_data[3] = (uint8_t)((gesture_data.center_y >> 8) & 0xFF);
    send_data[4] = (uint8_t)(gesture_data.center_y & 0xFF);
    send_data[5] = (uint8_t)((gesture_data.area >> 8) & 0xFF);
    send_data[6] = (uint8_t)(gesture_data.area & 0xFF);

    /* 发送手势数据 */
    Wire.slaveWrite(send_data, sizeof(send_data));
}

static void task_process_handler(void *arg)
{
    /* IIC 初始化 */
    Wire.begin((uint8_t)I2C_SLAVE_ADDRESS, sdaPin, sclPin, i2cFrequency);
    /* 注册接收数据的回调函数 */
    Wire.onReceive(iic_receive);
    /* 注册请求数据的回调函数 */
    Wire.onRequest(iic_request);

    while (true)
    {
        gesture_data_t recv_data;
        if (xQueueReceive(xQueueResultI, &recv_data, portMAX_DELAY))
        {
            gesture_data.gesture_type = recv_data.gesture_type;
            gesture_data.center_x     = recv_data.center_x;
            gesture_data.center_y     = recv_data.center_y;
            gesture_data.area         = recv_data.area;
        }
    }
}

void register_iic_data_send(const QueueHandle_t result_i,
                            const QueueHandle_t result_o)
{
    xQueueResultI = result_i;
    xQueueResultO = result_o;

    memset(&gesture_data, 0, sizeof(gesture_data));

    xTaskCreatePinnedToCore(task_process_handler, TAG, 4 * 1024, NULL, 5, NULL, 1);
}
