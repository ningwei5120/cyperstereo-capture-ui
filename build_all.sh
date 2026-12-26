#!/usr/bin/env bash
# 一键构建:data_cap 驱动 + stereo_ui 上位机
set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

source /opt/ros/humble/setup.bash

echo "==> [1/2] 构建 data_cap 驱动 (CyperstereoSDK/ros2)"
cd "$ROOT/CyperstereoSDK/ros2"
colcon build --symlink-install

echo "==> [2/2] 构建 stereo_ui 上位机"
cd "$ROOT/stereo_ui"
colcon build --symlink-install

echo ""
echo "构建完成。运行 ./run_ui.sh 启动上位机。"
