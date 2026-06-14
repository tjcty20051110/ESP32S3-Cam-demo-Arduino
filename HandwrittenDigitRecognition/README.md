# ESP32S3-Cam 手写数字识别示例（神经网络推理版）

## 简介

本示例基于 ESP32S3-Cam 摄像头模块，使用 **d2l 环境训练的 MLP 神经网络** 进行手写数字识别（0-9）。模型使用 MNIST 数据集训练（测试集准确率 ≥ 97%），通过对称 int8 量化后嵌入到 Arduino 工程中，ESP32S3 在 PSRAM 中加载权重并执行前向推理。

## 识别原理

1. **图像采集**：摄像头以 `RGB565` 格式、`240x240` 分辨率采集图像。
2. **灰度化与阈值分割**：将 RGB565 像素转换为灰度值（`Gray = 0.299R + 0.587G + 0.114B`），对白色背景上的黑色数字进行二值化（`Gray < 110` 为前景）。
3. **连通域分析**：使用栈实现的 Flood Fill 算法寻找最大连通域，过滤掉面积过小或过大的噪声区域，锁定数字区域包围盒。
4. **裁剪与缩放**：将裁剪出的数字区域保持宽高比缩放到 20×20 像素，并居中放置到 28×28 画布上（与 MNIST 训练分布一致），前景像素设为 1.0，背景为 0.0。
5. **神经网络推理**：调用 `mnist_forward()` 执行 MLP 前向：
   - 隐藏层：`hidden = ReLU(W1 · input + b1)`，`128` 个神经元
   - 输出层：`logits = W2 · hidden + b2`，`10` 个类别
   - 推理时利用 input 为 0/1 的特性，省去浮点乘法，直接累加 int8 权重
6. **后处理**：对 logits 计算 softmax 概率，取 argmax 类别作为识别结果，并换算为 0-100 置信度。

## 模型信息

| 项 | 值 |
|----|----|
| 架构 | MLP：784 → 128 → 10 |
| 训练数据 | MNIST（60k 训练 + 10k 测试） |
| 训练环境 | conda env `d2l`（PyTorch 2.5 + d2l 1.0.3） |
| 训练 epoch | 8 |
| float 准确率 | 97.61% |
| int8 反量化准确率 | 97.53% |
| 权重量化 | per-tensor 对称 int8（scale = max(|W|) / 127） |
| 权重总大小 | 101,770 字节（约 99.4 KB） |

## 文件结构

| 文件 | 说明 |
|------|------|
| `HandwrittenDigitRecognition.ino` | 主程序，创建队列并注册摄像头、数字检测、IIC 发送任务 |
| `camera_setting.c / .h` | 摄像头初始化配置（CAMERA_MODEL_ESP32S3_EYE） |
| `digit_detection.cpp / .hpp` | 手写数字识别核心逻辑（预处理 + MLP 推理） |
| `mnist_weights.h` | 自动生成的 int8 权重头文件（包含 W1/b1/W2/b2 及 scale 因子） |
| `train_mnist.py` | 训练脚本（在 d2l 环境运行） |
| `iic_data_send.cpp / .hpp` | IIC 从机数据发送模块 |

## 重新训练（如需要）

```bash
conda activate d2l
cd "E:\ESP32S3-Cam视觉模块\ESP32S3CAM3\HandwrittenDigitRecognition"
python train_mnist.py
```

训练完成后会重新生成 `mnist_weights.h`。脚本会自动从 torchvision 仓库（或 ossci-datasets s3 备份）下载 MNIST，并在 GPU（若可用）上训练约 1 分钟。

## 使用方式

### 硬件准备

- ESP32S3-Cam 视觉模块
- 白纸 + 黑色记号笔（或打印的黑色数字）
- 充足、均匀的光线环境（避免阴影）

### 软件烧录

1. 在 Arduino IDE 中打开 `HandwrittenDigitRecognition.ino`。
2. 选择开发板为 **ESP32S3 Dev Module**，确保 PSRAM 启用（`OPI PSRAM`）。
3. 编译并上传（首次编译会较慢，权重数组较大）。

### 使用建议

- **背景**：尽量使用白色背景，避免杂色干扰。
- **数字颜色**：使用黑色笔迹，与背景对比明显。
- **光线**：保持光线充足且均匀，避免摄像头过曝或欠曝。
- **数字大小**：建议数字占据画面中心区域，高度约占画面的 1/3 ~ 1/2（裁剪后约 16-200 像素宽）。
- **数字位置**：将数字放在摄像头视野中央，避免靠近边缘。
- **单数字**：本示例针对单个数字识别，多个数字时取最大连通域。

## 输出格式

### 串口日志

```
MNIST model loaded: input=784, hidden=128, output=10, test_acc=97.61%
Digit: 5, Conf: 92%, Center: (120, 120), Area: 1200
```

- `test_acc`：训练时 float 模型在测试集的准确率（仅供参考）
- `Digit`：识别出的数字（0-9），若未检测到有效数字则显示 255
- `Conf`：softmax 置信度（0-100），越高表示越可靠
- `Center`：数字区域在 240×240 图像中的中心坐标
- `Area`：数字前景像素面积

### IIC 数据输出（从机地址 0x52）

主设备发送 `0x01` 请求后，从机返回 4 字节数据：

| 字节 | 内容 | 说明 |
|------|------|------|
| 0 | digit | 识别数字 0-9，255 表示未识别 |
| 1 | confidence | 置信度 0-100 |
| 2 | center_x | 数字区域中心 X 坐标（0-240）|
| 3 | center_y | 数字区域中心 Y 坐标（0-240）|

## 内存占用

- int8 权重数组（const 全局）：约 99.4 KB，放置在 flash 中
- 灰度掩码（PSRAM）：240×240 = 57.6 KB
- 中间计算数组：784 + 128 + 10 个 float ≈ 3.7 KB（任务栈外）
- 任务栈：8 KB

总动态 RAM 约 70 KB，远低于 ESP32S3 的 512KB SRAM 加上 8MB PSRAM 容量。

## 注意事项

- 由于 ESP32S3 不支持完整 float SIMD，推理时使用 int32 累加器做伪量化，1 次前向约 1-2 帧/秒。
- 若识别效果不佳，可尝试调整 `digit_detection.cpp` 中的 `THRESHOLD`（默认 110）以适应不同光线。
- 模型对工整数字识别率高，对草书、连笔或极端倾斜的数字可能误识别。
- 图像上会绘制红色矩形框，标示当前检测到的数字区域。
- 若在 Arduino IDE 编译报 `section '.dram0.bss' will not fit in ...`，请确认开发板配置启用了 PSRAM，并把分区表改为 `Huge APP`。
