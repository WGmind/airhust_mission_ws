#!/usr/bin/env bash
# 起仿真前自检：进程重复 / 磁盘 / 模型完整性 / 模型名
fail=0

echo "=== 1. 进程是否重复 ==="
for n in roslaunch gzserver gzclient px4 mavros_node; do
  c=$(pgrep -x "$n" 2>/dev/null | wc -l)
  printf "  %-12s %s\n" "$n" "$c"
  if [ "$c" -gt 1 ]; then
    echo "    ⚠ 有 $c 个，先运行 tools/kill_all.sh"
    fail=1
  fi
done

echo "=== 2. 磁盘余量 ==="
avail_kb=$(df -Pk / | awk 'NR==2 {print $4}')
printf "  可用 %.1f GB\n" "$(echo "$avail_kb / 1048576" | bc -l 2>/dev/null || echo 0)"
if [ "$avail_kb" -lt 2000000 ]; then
  echo "  ⚠ 剩余 < 2 GB，先清理 /tmp/sim*.log 和 ~/.ros/log"
  fail=1
fi

echo "=== 3. 雷达模型完整性 ==="
pkg=$(rospack find airhust_complete_mission 2>/dev/null)
if [ -z "$pkg" ]; then
  echo "  ⚠ 找不到 airhust_complete_mission（先 source devel/setup.bash 或运行 l5）"
  fail=1
else
  m="$pkg/models/livox_mid360"
  if [ -f "$m/model.sdf" ] && grep -q always_on "$m/model.sdf"; then
    echo "  always_on ✅"
  else
    echo "  ⚠ model.sdf 缺 always_on（传感器可能不更新）"
    fail=1
  fi
  if [ -s "$m/mid360.csv" ]; then
    echo "  mid360.csv ✅ ($(du -h "$m/mid360.csv" | cut -f1))"
  else
    echo "  ⚠ mid360.csv 缺失，插件会加载失败"
    fail=1
  fi
fi

echo "=== 4. 飞机模型名（仿真已起时才检查）==="
names=$(timeout 5 rostopic echo -n1 /gazebo/model_states/name 2>/dev/null)
if [ -z "$names" ]; then
  echo "  仿真未运行，跳过"
else
  if echo "$names" | grep -q "^- iris$"; then
    echo "  模型名为 iris ✅（mapper 的 model_name 能匹配）"
  else
    echo "  ⚠ model_states 里没有 iris，缺省回退会拿错位姿"
    fail=1
  fi
fi

echo
if [ "$fail" -eq 0 ]; then
  echo "✅ 自检通过，可以起仿真"
else
  echo "❌ 自检发现问题，见上面 ⚠"
fi
exit "$fail"
