# 第三方代码来源与许可说明

## CyperstereoSDK（GPL-3.0）

`CyperstereoSDK/` 目录中的以下文件取自 [CyperstereoSDK](https://github.com/Cyperstereo/CyperstereoSDK)，版权归原作者所有，按 GNU General Public License v3.0 发布（见 `CyperstereoSDK/LICENSE` 及根目录 `LICENSE`）：

- `ros2/src/data_cap/`：`data_cap` ROS 2 驱动包（`capture_image_imu` 节点），相对 include 路径保持不变；
- `src/usb/uvc/`：`data_cap` 编译所需的最小 UVC 头文件与 Linux `uvc-v4l2.cc` 实现；
- `scripts/`：`setup_x86linux_camera.sh` 与 `setup_orangepi_camera.sh` 相机系统调优脚本。

这些文件在复制时未做功能性修改。原始 `data_cap/package.xml` 中的 `<license>TODO</license>` 按上游仓库的 GPLv3 许可理解。

## stereo_ui（MIT）

`stereo_ui/` 中的采集上位机代码（`main.py`、`main_window.py`、`ros_manager.py`、`recorder.py`、`imu_plot.py`、`mock_publisher.py`）源自原 `stereo` 项目，原许可为 MIT。为与随附的 GPLv3 驱动一起分发，本仓库整体采用 GPL-3.0 许可；若单独使用 `stereo_ui/` 而不包含 GPLv3 驱动代码，仍可按 MIT 许可使用。
