#!/usr/bin/env bash
# 启动模拟数据发布器(无相机时调试验录用)
set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

source /opt/ros/humble/setup.bash
source "$ROOT/stereo_ui/install/setup.bash"

echo "模拟发布 /cam0 /cam1 (20Hz) 与 /imu0 (50Hz),Ctrl-C 退出"
exec ros2 run stereo_ui mock_publisher
