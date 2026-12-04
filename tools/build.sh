#!/usr/bin/env bash
# 一键编译 + 自检
set -e
cd "$(dirname "$0")/.."
[ -f /opt/ros/noetic/setup.bash ] && source /opt/ros/noetic/setup.bash
# 感知依赖仿真工作空间里的 livox_ros_driver2（如果存在就先 source）
if [ -f "$HOME/airhust_ws/devel/setup.bash" ]; then
  source "$HOME/airhust_ws/devel/setup.bash"
  export CMAKE_PREFIX_PATH="$HOME/airhust_ws/devel:$CMAKE_PREFIX_PATH"
fi
catkin_make "$@"
source devel/setup.bash
echo "--- 包检查 ---"
for p in mission_msgs mission_core perception_pcl perception_vision; do
  if rospack find "$p" >/dev/null 2>&1; then
    echo "  ✅ $p"
  else
    echo "  ❌ $p 找不到"
  fi
done
echo "--- launch 检查 ---"
for f in mission_core/launch/mission.launch perception_vision/launch/vision.launch; do
  if [ -f "src/$f" ]; then
    pkg=${f%%/*}
    roslaunch --files "$pkg" "$(basename $f)" >/dev/null 2>&1 \
      && echo "  ✅ $f" || echo "  ⚠️ $f 解析失败"
  fi
done
echo "构建完成"
