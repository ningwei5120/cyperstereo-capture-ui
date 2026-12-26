# Cyperstereo 双目 + IMU 采集上位机

独立的 ROS 2 Humble 采集工程，用于驱动 Cyperstereo 双目+IMU 相机，在 PyQt5 界面中实时显示左右目图像与 IMU 数据，并将数据录制为 rosbag2 数据集。

本项目从原 `stereo` 工程中拆出「采集上位机」及其最小运行依赖（`data_cap` 驱动与所需 UVC 头文件/源码），不包含 OpenVINS、SLAM 控制界面与 ArUco 标签融合功能。

## 目录结构

```
cyperstereo-capture-ui/
├── CyperstereoSDK/                  # 随附的最小驱动依赖(源自官方 CyperstereoSDK, GPLv3)
│   ├── LICENSE                      # GPL-3.0 全文
│   ├── ros2/src/data_cap/           # data_cap ROS 2 驱动包(capture_image_imu 节点)
│   ├── src/usb/uvc/                 # 驱动编译所需的 UVC 头文件与 Linux v4l2 实现
│   └── scripts/                     # 相机系统调优脚本(x86 / OrangePi)
├── stereo_ui/                       # ament_python 采集上位机包(MIT)
│   ├── package.xml
│   ├── setup.py                     # console_scripts: stereo_ui, mock_publisher
│   └── stereo_ui/
│       ├── main.py                  # 入口
│       ├── main_window.py           # 主窗口(四大功能区)
│       ├── ros_manager.py           # rclpy 线程 / USB 检测 / 驱动进程管理 / 话题订阅
│       ├── recorder.py              # rosbag2 录制 + 数据集摘要解析
│       ├── imu_plot.py              # IMU 模长实时曲线
│       └── mock_publisher.py        # 无相机调试用的模拟发布器
├── tests/test_ui_e2e.py             # 无硬件端到端冒烟测试(offscreen)
├── build_all.sh                     # 一键构建 data_cap + stereo_ui
├── run_ui.sh                        # 启动上位机
├── run_mock.sh                      # 启动模拟数据
├── LICENSE                          # GPL-3.0(整仓,因包含 GPLv3 驱动代码)
└── NOTICE.md                        # 第三方代码来源与许可说明
```

## 环境要求

- Ubuntu 22.04 + ROS 2 Humble（`/opt/ros/humble/setup.bash`）
- 系统依赖：`python3-pyqt5`、`python3-opencv`、`python3-numpy`、`python3-yaml`、`python3-colcon-common-extensions`、`ros-humble-cv-bridge`、`ros-humble-image-transport`、`ros-humble-sensor-msgs`、`ros-humble-rosbag2`
- 相机权限：当前用户加入 `video` 组（`sudo usermod -aG video $USER` 后重新登录）
- USB VID/PID：`04b4:00f9`（用于界面上的「相机连接」状态灯判定）

可选系统调优（采集前执行一次，`--now` 不改 GRUB、不重启）：

```bash
# x86 主机
sudo bash CyperstereoSDK/scripts/setup_x86linux_camera.sh --now
# OrangePi / ARM 主机
sudo bash CyperstereoSDK/scripts/setup_orangepi_camera.sh --now
```

不加 `--now` 时脚本会修改 GRUB 启动参数，需重启后生效。

## 快速开始

```bash
cd cyperstereo-capture-ui

# 1. 构建（colcon symlink 安装，之后修改 Python 代码无需重新构建）
./build_all.sh

# 2. 启动上位机
./run_ui.sh
```

如需自定义 SDK 驱动工作空间位置，可设置环境变量 `CYPERSTEREO_SDK_INSTALL=<path>/CyperstereoSDK/ros2/install`；未设置时 `ros_manager.py` 会从本文件所在目录向上自动查找 `CyperstereoSDK/ros2/install`。

## 功能

1. **环境控制**：「初始化/清除 ROS 节点」，清理残留的 `capture_image_imu`、`ros2 bag record`、模拟器进程，重启 ROS daemon 并清空画面。
2. **相机与驱动**：启动/优雅停止 `data_cap` 驱动子进程；三状态灯 1 Hz 轮询——USB 连接、驱动进程存活、最近 3 秒内真实数据流（按实际收到数据的图像路数与 IMU 计数，避免空发布者误报）。
3. **数据显示**：左右目画面（自动等比缩放，约 15 Hz 节流 + FPS 计数）、IMU 六轴数值/时间戳/频率、`|acc|` 与 `|gyro|` 模长实时曲线。
4. **数据集录制**：rosbag2 (sqlite3)，选择目录与名称（自动去非法字符、重名加 `_1` 后缀），动态录制当前活跃话题；停止后自动生成数据集摘要（时长、消息总数、各话题消息数、文件列表、磁盘大小）并可一键打开文件夹。默认保存目录 `~/datasets`。

## 无相机调试

```bash
# 终端 1
./run_mock.sh        # 发布 /cam0 /cam1 (20Hz) + /imu0 (50Hz)
# 终端 2
./run_ui.sh          # 除真实打开相机外，显示与录制功能均可验证
```

## 话题约定

| 话题 | 类型 | 说明 |
|---|---|---|
| `/cam0/image_raw` | `sensor_msgs/msg/Image` | 左目（bgr8 或 mono8） |
| `/cam1/image_raw` | `sensor_msgs/msg/Image` | 右目 |
| `/cam2/image_raw` | `sensor_msgs/msg/Image` | 左前（四目 SKU） |
| `/cam3/image_raw` | `sensor_msgs/msg/Image` | 右前（四目 SKU） |
| `/imu0` | `sensor_msgs/msg/Imu` | IMU（线性加速度 m/s²，角速度 rad/s） |

QoS 为 `BEST_EFFORT`（sensor data），与驱动及录制的 rosbag2 一致。

## 测试

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
QT_QPA_PLATFORM=offscreen python3 tests/test_ui_e2e.py
```

该测试需要 `mock_publisher` 或真实驱动正在发布数据，覆盖：数据流入 → 状态轮询 → 录制/停止 → 摘要校验 → 环境清理。

## 常见问题

- **打开相机后驱动状态红/黄**：查看日志区驱动输出；多为相机被占用（先关闭其它取流程序）或权限不足（确认在 `video` 组）。
- **数据发布灯不亮但驱动正常**：ISP 预热需几秒，稍候；四目 SKU 帧率受 CPU 影响。
- **录制按钮提示「没有可录制的话题」**：说明 `/cam0` `/cam1` `/imu0` 均无发布者，先打开相机（或运行 `./run_mock.sh`）。
- **启动时出现 NumPy 2.x 与 `cv_bridge` 的 `_ARRAY_API not found` 告警**：ROS 2 Humble 的 `cv_bridge` 使用 NumPy 1.x ABI 编译，若环境中通过 pip 升级到了 NumPy 2.x 会出现该告警。执行 `python3 -m pip install 'numpy<2'` 降级后重启即可；Ubuntu 22.04 系统自带的 `python3-numpy`（1.21.x）不受影响。

## 许可与致谢

- 本仓库整体按 **GPL-3.0** 发布，因为包含来自 [CyperstereoSDK](https://github.com/Cyperstereo/CyperstereoSDK) 的 GPLv3 驱动代码（`CyperstereoSDK/`）。
- `stereo_ui/` 下采集上位机代码原为 MIT 许可，详见 [NOTICE.md](NOTICE.md)。
