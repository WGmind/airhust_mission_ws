#!/usr/bin/env bash
# 精确清理仿真相关进程（按可执行文件名，不误杀编辑器/终端）
set +e
killed=0
for n in roslaunch gzserver gzclient px4 mavros_node rosmaster rosout \
         cloud_register_mapper mission_node truth_grid_node grid_from_cloud perception_node; do
  if pkill -x "$n" 2>/dev/null; then
    echo "  已清理 $n"
    killed=$((killed+1))
  fi
done
sleep 1
# 兜底：确保 gzserver 真的没了
pkill -9 -x gzserver 2>/dev/null
pkill -9 -x px4 2>/dev/null
echo "完成（处理 $killed 类进程）"
echo "检查残留："
pgrep -l -x gzserver; pgrep -l -x px4; pgrep -l -x mavros_node; pgrep -l -x roslaunch
