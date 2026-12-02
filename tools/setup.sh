#!/usr/bin/env bash
# 新队友第一次跑：装依赖 + 编译
set -e
cd "$(dirname "$0")/.."
source /opt/ros/noetic/setup.bash
echo "=== 安装依赖（需要 sudo）==="
sudo apt update
sudo apt install -y ros-noetic-pcl-ros ros-noetic-pcl-conversions \
  ros-noetic-cv-bridge ros-noetic-mavros-msgs python3-opencv
echo "=== 编译 ==="
bash tools/build.sh
echo "=== 完成，记得每个新终端执行 source devel/setup.bash ==="
