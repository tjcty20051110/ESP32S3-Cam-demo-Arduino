# ImageTransmit 图像回传示例

## 功能说明

本示例基于 ESP32S3-Cam 模块，通过 WiFi STA 模式连接路由器，并启动 HTTP 服务器，提供 MJPEG 实时视频流回传功能。

## 文件说明

| 文件 | 说明 |
|------|------|
| `ImageTransmit.ino` | 主程序，初始化 WiFi、摄像头、HTTP 服务器 |
| `camera_setting.c` / `camera_setting.h` | 摄像头初始化代码，使用 `CAMERA_MODEL_ESP32S3_EYE` 定义 |

## 使用步骤

### 1. 配置 WiFi

在 `ImageTransmit.ino` 中修改以下宏定义：

```cpp
#define WIFI_SSID "YOUR_SSID"
#define WIFI_PASSWORD "YOUR_PASSWORD"
```

将 `YOUR_SSID` 和 `YOUR_PASSWORD` 替换为你的 WiFi 名称和密码。

### 2. 烧录程序

1. 使用 USB 数据线连接 ESP32S3-Cam 开发板到电脑。
2. 在 Arduino IDE 中选择开发板：**ESP32S3 Dev Module**。
3. 选择正确的 COM 端口。
4. 点击上传，等待编译和烧录完成。

### 3. 查看串口输出

打开 Arduino IDE 的串口监视器（波特率 115200），等待设备连接 WiFi。当串口输出如下内容时，表示已成功连接：

```
I (xxxx) ImageTransmit: WiFi connected
I (xxxx) ImageTransmit: IP address: 192.168.x.xxx
```

### 4. 查看视频流

在同一局域网内的电脑或手机浏览器中，输入串口打印的 IP 地址：

- **首页（嵌入视频流）**：`http://192.168.x.xxx/`
- **直接视频流**：`http://192.168.x.xxx/stream`

打开首页即可看到实时视频画面。直接访问 `/stream` 可获取 MJPEG 流，用于其他程序或嵌入式页面调用。

## 技术参数

- 摄像头格式：JPEG
- 分辨率：VGA（640x480）
- HTTP 端口：80
- 视频流路径：`/stream`
- 首页路径：`/`

## 注意事项

- 确保 WiFi 为 2.4GHz 频段，ESP32S3 不支持 5GHz WiFi。
- 如果视频流卡顿，可尝试降低分辨率（如改为 `FRAMESIZE_QVGA`）。
- 首次烧录后可能需要按一下复位键。
