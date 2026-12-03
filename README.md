# AirHust 第五关 · 综合任务

17 m × 8 m 场地：起飞 → 避障 → 穿门/穿环 → 视觉识别 → 降落。

## 快速开始

```bash
git clone <本仓库>
cd airhust_mission_ws
bash tools/setup.sh        # 装依赖 + 编译
bash tools/build.sh        # 以后每次编译+自检
```

每个新终端：

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
```

## 包结构

| 包 | 负责人 | 内容 |
| --- | --- | --- |
| `mission_msgs` | 全员（定死） | 公共消息 |
| `mission_core` | 避障 | 状态机、避障、穿门控制 |
| `perception_pcl` | 点云 | 点云→栅格、门/环检测 |
| `perception_vision` | 视觉 | 二维码、图片匹配 |
| `airhust_complete_mission` | 课程提供 | 场地 world + 随机生成脚本 |

## 分支约定

- `main`：永远能编译、能跑
- `feat/mission` / `feat/pcl` / `feat/vision`：各自开发
- 每天至少合并一次

## 文档

- [接口约定](docs/接口约定.md)

## 环境（两个工作空间共存）

本项目依赖**两个** catkin 工作空间：

| 工作空间 | 内容 |
| --- | --- |
| `~/airhust_mission_ws` | 团队代码（mission_core / perception / mission_msgs） |
| `~/airhust_ws` | 仿真环境（simulation / cloud_register_mapping / PX4 模型） |

**坑**：两个 `devel/setup.zsh` 会互相覆盖 `ROS_PACKAGE_PATH` 和 `CMAKE_PREFIX_PATH`，
后 source 的那个会把前者挤掉，导致 `roslaunch` 报
`Cannot locate node of type [...] in package [...]`。

正确做法（`l5()` 函数已封装）：

```bash
source /opt/ros/noetic/setup.zsh
source ~/airhust_mission_ws/devel/setup.zsh
source ~/airhust_ws/devel/setup.zsh

# 两个 devel 都放进 CMAKE_PREFIX_PATH（roslaunch 靠它找可执行文件）
export CMAKE_PREFIX_PATH="$HOME/airhust_mission_ws/devel:$HOME/airhust_ws/devel:$CMAKE_PREFIX_PATH"
export ROS_PACKAGE_PATH="$HOME/airhust_mission_ws/src:$HOME/airhust_ws/src:$ROS_PACKAGE_PATH"
```

验证：

```bash
rosrun --prefix 'true' mission_core mission_node      # 无输出=成功
rosrun --prefix 'true' simulation cloud_register_mapper
```

## 一键启动

```bash
l5sim                  # 仿真 + 点云链路 + 感知 + 任务节点
l5sim randomize:=false # 固定布局
l5sim sim:=false       # 只起任务侧节点
```

> 注意：`/livox/lidar` 是 ray 传感器，**需要 Gazebo GUI/渲染**才出数据；
> 纯 headless（无 DISPLAY）时 `/cloud_registered` 会一直是空的。
