# ESP32S3-Cam 手势识别例程

## 一、功能简介

本例程基于 ESP32S3-Cam 视觉模块，利用摄像头采集 RGB565 图像，通过**肤色分割**与**射线法手指计数**实现三种手势识别：

| 手势 | 说明 | 手指数量 |
|------|------|----------|
| FIST | 握拳 | 0~1 根 |
| POINT | 指向（单指/剪刀手） | 2~3 根 |
| OPEN | 手掌张开 | 4~5 根 |

识别结果通过 **IIC 从机** 输出，供主控（Arduino、STM32、ESP32、树莓派等）读取。

---

## 二、手势识别原理

### 1. 肤色分割（Skin Color Segmentation）

在 RGB565 图像上，肤色具有以下颜色特征：
- **R（红色分量）较高**
- **G（绿色分量）中等**
- **B（蓝色分量）较低**

程序使用简化的 RGB 阈值判断肤色：
```
R > 80  &&  G > 40  &&  B > 20
(R - G) > 10  &&  (G - B) > 5  &&  (R - B) > 15
```

### 2. 连通域分析（Connected Component Analysis）

对二值化后的肤色图像进行 **BFS（广度优先搜索）** 连通域分析，找到面积最大的肤色区域，视为手掌区域。同时计算：
- 手掌中心坐标 `(center_x, center_y)`
- 肤色区域面积 `area`
- 边界框 `(left, top, right, bottom)`

### 3. 射线法手指计数（Ray-based Finger Counting）

从手掌中心向外发射 **36 条射线**（覆盖 360°），统计每条射线从肤色区域过渡到非肤色区域的次数。每个手指会产生一次"肤色→非肤色"的过渡，因此过渡次数约等于手指数量。

同时结合**水平扫描峰值法**进行辅助判断，提高手指计数鲁棒性。

### 4. 手势分类

| 手指数 | 手势类型 | 编码 |
|--------|----------|------|
| 0~1    | FIST     | 0    |
| 2~3    | POINT    | 1    |
| 4+     | OPEN     | 2    |
| 其他   | UNKNOWN  | 3    |

---

## 三、文件结构

```
GestureRecognition/
├── GestureRecognition.ino    # 主程序：创建队列、注册任务
├── camera_setting.c / .h     # 摄像头初始化（ESP32S3_EYE）
├── gesture_detection.cpp / .hpp  # 手势检测逻辑（肤色分割 + 手指计数）
├── iic_data_send.cpp / .hpp  # IIC 从机数据发送
└── README.md                 # 本说明文档
```

---

## 四、使用方式

### 1. 硬件连接

- **ESP32S3-Cam 模块**：使用板载摄像头（OV2640/OV3660）
- **IIC 接口**：
  - SDA -> GPIO 47
  - SCL -> GPIO 48
  - 从机地址：`0x52`

### 2. 软件编译

1. 打开 **Arduino IDE**，安装 ESP32 开发板支持包（版本 2.0.x 及以上）。
2. 选择开发板：**ESP32S3 Dev Module**。
3. 打开 `GestureRecognition.ino`，编译并上传。

### 3. 主控读取数据

主控通过 IIC 向地址 `0x52` 发送请求，即可读取 7 字节数据：

| 字节 | 内容 | 说明 |
|------|------|------|
| 0 | gesture_type | 手势类型：0=FIST, 1=POINT, 2=OPEN, 3=UNKNOWN |
| 1 | center_x 高字节 | 手掌中心 X 坐标 |
| 2 | center_x 低字节 | |
| 3 | center_y 高字节 | 手掌中心 Y 坐标 |
| 4 | center_y 低字节 | |
| 5 | area 高字节 | 肤色区域面积 |
| 6 | area 低字节 | |

#### Arduino 读取示例：
```cpp
#include <Wire.h>
#define I2C_ADDR 0x52

void setup() {
  Wire.begin();
  Serial.begin(115200);
}

void loop() {
  Wire.requestFrom(I2C_ADDR, 7);
  if (Wire.available() >= 7) {
    uint8_t gesture = Wire.read();
    uint16_t cx = (Wire.read() << 8) | Wire.read();
    uint16_t cy = (Wire.read() << 8) | Wire.read();
    uint16_t area = (Wire.read() << 8) | Wire.read();

    const char* names[] = {"FIST", "POINT", "OPEN", "UNKNOWN"};
    Serial.printf("Gesture: %s, Center: (%d, %d), Area: %d\n",
                  names[gesture % 4], cx, cy, area);
  }
  delay(100);
}
```

---

## 五、注意事项

1. **光照条件**：肤色分割对光照敏感，建议在均匀光照环境下使用，避免强光直射或背光。
2. **背景干扰**：尽量让手部与背景有明显色差，避免肤色背景（如木质桌面、肤色墙壁）。
3. **手部距离**：建议手部距离摄像头 20~60cm，确保手掌在画面中占据适当比例。
4. **阈值调整**：如识别效果不佳，可在 `gesture_detection.cpp` 中调整 `SKIN_R_MIN`、`SKIN_G_MIN` 等肤色阈值。
5. **图像分辨率**：程序使用 `FRAMESIZE_240X240`，在画质与处理速度之间取得平衡。

---

## 六、输出格式（串口调试）

程序运行时通过串口输出识别结果，格式如下：
```
I (1234) gesture_detection: Gesture: OPEN, Fingers: 5, Center: (120, 110), Area: 3500
I (1235) gesture_detection: Gesture: FIST, Fingers: 0, Center: (115, 108), Area: 2800
I (1236) gesture_detection: Gesture: POINT, Fingers: 2, Center: (118, 112), Area: 3200
```

---

## 七、版本信息

- 适配硬件：ESP32S3-Cam（ESP32S3-EYE）
- 开发框架：Arduino ESP32
- 摄像头格式：RGB565, 240x240
- IIC 从机地址：0x52
