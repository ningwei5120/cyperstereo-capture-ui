#!/usr/bin/env bash
# 启动 Cyperstereo 双目+IMU 采集上位机
set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

source /opt/ros/humble/setup.bash
source "$ROOT/CyperstereoSDK/ros2/install/setup.bash"
source "$ROOT/stereo_ui/install/setup.bash"
export CYPERSTEREO_SDK_INSTALL="$ROOT/CyperstereoSDK/ros2/install"

exec ros2 run stereo_ui stereo_ui
