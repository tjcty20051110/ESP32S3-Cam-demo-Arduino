# ESP32S3-Cam 视觉模块项目

## 一、简介

ESP32S3-Cam 是基于 **ESP32-S3** 芯片的视觉模块，集成摄像头接口，支持多种 AI 视觉应用。ESP32-S3 搭载 Xtensa® 双核 240MHz 处理器，支持 Wi-Fi 4 和 BLE 5.0，配备 8MB PSRAM，能够流畅运行图像采集、实时处理和 AI 推理任务。本模块适用于人脸识别、物体检测、手势识别、SLAM 等嵌入式视觉场景，可通过 IIC 接口与 Arduino、STM32、树莓派等主控通信。

---

## 二、硬件说明

| 参数 | 说明 |
|------|------|
| 主控芯片 | ESP32-S3，Xtensa® 32 位 LX7 双核，最高 240MHz |
| 无线通信 | Wi-Fi 4 (802.11 b/g/n)、BLE 5.0 + BLE Mesh |
| 摄像头 | 支持 OV2640 / OV3660，最高 200 万像素 |
| PSRAM | 8MB，用于图像缓冲和算法运行 |
| 存储 | 支持外接 SD 卡（部分板型） |
| IIC 接口 | SDA = GPIO47，SCL = GPIO48，从机地址 0x52 |
| USB | 支持 USB OTG / 串口下载 |
| 供电 | 5V USB 或 3.3V 稳压输入 |

### 模块引脚示意

![ESP32S3-Cam 模块引脚图](./images/esp32s3cam_board.png)

### IIC 接线方式

ESP32S3-Cam 作为 IIC 从机，可与各类主控连接：

| ESP32S3-Cam | 主控（Arduino / STM32 / 树莓派） |
|-------------|--------------------------------|
| GPIO47 (SDA) | SDA |
| GPIO48 (SCL) | SCL |
| GND | GND |
| 3.3V / 5V | 3.3V / 5V（按模块要求） |

> 注意：ESP32S3-Cam 的 IIC 为从机模式，主控需作为 IIC 主机发起通信。

---

## 三、目录结构

```
ESP32S3CAM3/
├── ImageTransmit/              # 图像回传示例
├── FaceDetection/              # 人脸识别示例
├── ColorDetection/             # 颜色识别示例
├── GestureRecognition/         # 手势识别示例
├── HandwrittenDigitRecognition/      # 手写数字识别（神经网络推理版，d2l 训练 MNIST）
├── HandwrittenDigitRecognition_Template/ # 手写数字识别（模板匹配版，无需训练）
├── MonoVisualSLAM/             # 单目视觉 SLAM 示例
├── images/                     # 示例效果展示图片
└── README.md                   # 本说明文档
```

---

## 四、示例说明

### 1. ImageTransmit — 图像回传

**功能简介**：通过 WiFi 连接路由器，启动 HTTP 服务器，提供 MJPEG 实时视频流。在同一局域网内的浏览器中输入模块 IP 地址即可查看实时画面。

**原理简述**：摄像头以 JPEG 格式、VGA（640×480）分辨率采集图像，通过 FreeRTOS 任务将图像帧推送到 HTTP 流端点，浏览器以 `multipart/x-mixed-replace` 方式连续接收并显示。

**效果展示**：

![图像回传效果](./images/esp32s3cam_board.png)

> 注：ImageTransmit 为纯视频流示例，无独立效果截图，使用模块示意图展示。

---

### 2. FaceDetection — 人脸识别

**功能简介**：实时检测画面中的人脸，输出人脸中心坐标和检测框尺寸，支持通过 IIC 将结果发送给主控。

**原理简述**：基于 Haar 特征或轻量级 CNN 人脸检测模型，在 240×240 的 RGB565 图像上扫描并定位人脸区域，计算人脸中心点 `(center_x, center_y)` 和框的宽高。

**效果展示**：

![人脸识别效果](./images/face_demo.png)

---

### 3. ColorDetection — 颜色识别

**功能简介**：识别画面中的红色和蓝色色块，输出色块的中心坐标和检测框尺寸，支持 IIC 数据输出。

**原理简述**：在 RGB565 图像中对红、蓝通道进行阈值分割，提取连通域并计算色块的几何中心与边界框。可分别检测红色（寄存器 0x00）和蓝色（寄存器 0x01）。

**效果展示**：

![颜色识别效果](./images/color_demo.png)

---

### 4. GestureRecognition — 手势识别

**功能简介**：识别三种手势：握拳（FIST）、指向（POINT）、手掌张开（OPEN），通过 IIC 输出手势类型和手掌中心坐标。

**原理简述**：采用肤色分割（RGB 阈值）提取手掌区域，通过 BFS 连通域分析定位手掌，再使用射线法（36 条射线）统计手指数量，最后根据手指数量分类手势。

**效果展示**：

![手势识别效果](./images/gesture_demo.png)

---

### 5. HandwrittenDigitRecognition — 手写数字识别

**功能简介**：识别白纸上的黑色手写数字（0-9），无需神经网络框架，纯 C/C++ 实现，适合资源受限场景。

**原理简述**：灰度化 → 阈值分割 → Flood Fill 连通域分析 → 缩放为 7×7 网格特征提取 → 与预存模板进行欧氏距离匹配 → 输出最相似数字和置信度。

**效果展示**：

![手写数字识别效果](./images/digit_demo.png)

---

### 6. MonoVisualSLAM — 单目视觉 SLAM

**功能简介**：在 ESP32S3-Cam 上实现简易单目视觉 SLAM，通过特征点跟踪估算相机平面运动向量，并维护稀疏地图点。

**原理简述**：
1. **Shi-Tomasi 角点检测**：提取图像中的强角点（最多 80 个）。
2. **光流跟踪**：在 8 像素邻域内使用 7×7 SSD 匹配上一帧角点。
3. **运动估计**：计算成功匹配角点的平均位移向量 `(dx, dy)`。
4. **地图维护**：维护最多 50 个稀疏地图点，新点赋予固定深度初始化。

> 单目 SLAM 存在尺度不确定性，输出为像素级相对位移。

**效果展示**：

![单目视觉 SLAM 效果](./images/slam_demo.png)

---

## 五、开发环境搭建

### 1. 安装 Arduino IDE

下载并安装 [Arduino IDE](https://www.arduino.cc/en/software)（推荐 1.8.x 或 2.x 版本）。

### 2. 添加 ESP32 开发板支持

1. 打开 Arduino IDE，进入 **文件 → 首选项**。
2. 在 **附加开发板管理器网址** 中添加：
   ```
   https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json
   ```
3. 进入 **工具 → 开发板 → 开发板管理器**，搜索 `ESP32` 并安装（版本 ≥ 2.0.11）。

### 3. 选择开发板

在 **工具 → 开发板** 中选择：

```
ESP32 Arduino → ESP32S3 Dev Module
```

### 4. 其他设置

| 参数 | 推荐值 |
|------|--------|
| Upload Speed | 921600 |
| USB CDC On Boot | Enabled |
| CPU Frequency | 240MHz |
| Flash Mode | QIO 80MHz |
| Flash Size | 8MB |
| Partition Scheme | Huge APP (3MB No OTA / 1MB SPIFFS) |

---

## 六、烧录步骤

1. **连接硬件**：使用 USB 数据线将 ESP32S3-Cam 开发板连接到电脑。
2. **选择端口**：在 Arduino IDE 中进入 **工具 → 端口**，选择对应的 COM 端口（如 `COM3`）。
3. **打开示例**：进入 **文件 → 打开**，选择对应示例目录下的 `.ino` 文件（如 `ImageTransmit/ImageTransmit.ino`）。
4. **上传程序**：点击 **上传** 按钮（→），等待编译和烧录完成。
5. **打开串口监视器**：上传完成后，点击 **工具 → 串口监视器**，波特率设置为 **115200**，查看模块输出日志。

> 提示：首次烧录后可能需要按一下模块上的 **复位键（RST）** 才能正常运行。

---

## 七、串口输出示例

### ImageTransmit

```
I (xxxx) ImageTransmit: WiFi connected
I (xxxx) ImageTransmit: IP address: 192.168.x.xxx
```

在浏览器中访问 `http://192.168.x.xxx/` 查看实时视频流。

### FaceDetection

```
I (1234) face_detection: Face detected: center=(120, 110), width=80, height=90
I (1235) face_detection: Face detected: center=(122, 108), width=78, height=88
```

### ColorDetection

```
I (1234) color_detection: Red: center=(100, 120), w=40, h=35
I (1235) color_detection: Blue: center=(180, 90), w=50, h=45
```

### GestureRecognition

```
I (1234) gesture_detection: Gesture: OPEN, Fingers: 5, Center: (120, 110), Area: 3500
I (1235) gesture_detection: Gesture: FIST, Fingers: 0, Center: (115, 108), Area: 2800
I (1236) gesture_detection: Gesture: POINT, Fingers: 2, Center: (118, 112), Area: 3200
```

### HandwrittenDigitRecognition

```
Digit: 5, Confidence: 87, Center: (120, 120), Area: 1200
Digit: 3, Confidence: 92, Center: (115, 118), Area: 1100
```

### MonoVisualSLAM

```
features=45 tracked=32 map=12 dx=1.25 dy=-0.80
features=48 tracked=35 map=14 dx=0.60 dy=1.20
```

- `features`：当前帧检测到的角点总数
- `tracked`：与上一帧成功匹配的角点数
- `map`：维护的地图点总数
- `dx/dy`：估计的相机运动向量（像素）

---

## 八、IIC 数据格式说明

ESP32S3-Cam 作为 IIC 从机，设备地址统一为 **0x52**。主控通过 IIC 发送寄存器地址后读取对应数据。

### 各示例 IIC 数据格式

| 示例 | 寄存器 | 数据格式（unsigned char） |
|------|--------|--------------------------|
| **FaceDetection** | 0x01 | `data[0]`：人脸中心 X 坐标<br>`data[1]`：人脸中心 Y 坐标<br>`data[2]`：检测框宽度<br>`data[3]`：检测框长度 |
| **ColorDetection** | 0x00 | `data[0]`：红色中心 X 坐标<br>`data[1]`：红色中心 Y 坐标<br>`data[2]`：红色检测框宽度<br>`data[3]`：红色检测框长度 |
| **ColorDetection** | 0x01 | `data[0]`：蓝色中心 X 坐标<br>`data[1]`：蓝色中心 Y 坐标<br>`data[2]`：蓝色检测框宽度<br>`data[3]`：蓝色检测框长度 |
| **GestureRecognition** | 默认读取 7 字节 | `data[0]`：手势类型（0=FIST, 1=POINT, 2=OPEN, 3=UNKNOWN）<br>`data[1~2]`：手掌中心 X 坐标（高/低字节）<br>`data[3~4]`：手掌中心 Y 坐标（高/低字节）<br>`data[5~6]`：肤色区域面积（高/低字节） |
| **HandwrittenDigitRecognition** | 发送 0x01 后读 4 字节 | `data[0]`：识别数字 0-9（255=未识别）<br>`data[1]`：置信度 0-100<br>`data[2]`：中心 X 坐标<br>`data[3]`：中心 Y 坐标 |
| **MonoVisualSLAM** | 发送 0x01 后读 6 字节 | `data[0~1]`：运动向量 dx（低/高字节，有符号，单位 0.01 像素）<br>`data[2~3]`：运动向量 dy（低/高字节）<br>`data[4]`：当前地图点数量（0~50）<br>`data[5]`：当前帧特征点数量（0~80） |

### Arduino 主控读取示例

```cpp
#include <Wire.h>
#define I2C_ADDR 0x52

void setup() {
  Wire.begin();
  Serial.begin(115200);
}

void loop() {
  // 示例：读取 4 字节数据（以 FaceDetection 为例）
  Wire.requestFrom(I2C_ADDR, 4);
  if (Wire.available() >= 4) {
    uint8_t cx = Wire.read();
    uint8_t cy = Wire.read();
    uint8_t w  = Wire.read();
    uint8_t h  = Wire.read();
    Serial.printf("Face: center=(%d, %d), size=%dx%d\n", cx, cy, w, h);
  }
  delay(100);
}
```

---

## 九、注意事项

1. **WiFi 频段**：ESP32S3 仅支持 2.4GHz WiFi，不支持 5GHz。
2. **IIC 电平**：确保主控与 ESP32S3-Cam 的 IIC 电平一致（3.3V）。
3. **光照条件**：视觉算法对光线敏感，建议在均匀光照环境下使用，避免强光直射或背光。
4. **摄像头分辨率**：部分示例使用 240×240 分辨率以平衡画质和处理速度，如需更高分辨率可在代码中调整。
5. **首次运行**：烧录后若串口无输出，请按一下模块上的复位键。
6. **单目 SLAM 限制**：MonoVisualSLAM 存在尺度不确定性、无闭环检测、纯旋转敏感等局限，适用于演示和简单场景。

---

## 十、参考与扩展

- [Espressif Arduino-ESP32 文档](https://docs.espressif.com/projects/arduino-esp32/)
- [OV2640 摄像头 datasheet](https://www.ovt.com/download/sensor_pdf/OV2640.pdf)
- 手势识别参考：肤色分割 + 射线法手指计数
- SLAM 参考：Shi & Tomasi, *Good Features to Track* (CVPR 1994); Lucas & Kanade, *An Iterative Image Registration Technique* (IJCAI 1981)

---

> **作者**：ESP32S3-Cam 视觉模块项目团队  
> **日期**：2026-06-15
