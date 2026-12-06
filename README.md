# AirHust 第五关 · 综合任务

ROS Noetic + PX4 SITL 的无人机综合任务实现：17 m × 8 m 场地内完成
**起飞 → 避障 → 穿门 → 绕跳关通道 → 穿环 → 二维码识别 → 目标图降落**。

## 架构

```
Gazebo / PX4 SITL
      │  /livox/lidar (CustomMsg)
      ├──────────────► cloud_register_mapping ──► /cloud_registered (PointCloud2, world)
      │                                                    │
      │                                          grid_from_cloud
      │                                                    │ /obstacle_grid (task 坐标)
      │                                                    ▼
      └──► perception_node ──► /perception/{avoid_*, gate_center, ring_pose}
                                   │
                                   ▼
                             mission_node（状态机）
                                   │
                     ┌─────────────┴──────────────┐
                     ▼                            ▼
            /mavros/setpoint_raw/local     /mission/phase
                     │
               vision_node ──► /qr_result、/target_image
```

- 规划：`/obstacle_grid` 上做 A*（8 邻域 + 视线简化），纯追踪跟踪，近距切向势场兜底
- 控制：位置/速度双模，横向独立限幅 + 世界系速度阻尼
- 感知：点云累积建图（命中计数滤噪）、门洞/环心检测、YOLO 图片识别

## 包结构

| 包 | 内容 |
| --- | --- |
| `mission_msgs` | 公共消息（`Phase` / `QrResult` / `TargetPose`） |
| `mission_core` | 状态机、A* 规划、纯追踪、门/环穿越、栅格节点 |
| `perception_pcl` | 点云处理、门洞与环心检测 |
| `perception_vision` | 二维码解码、目标图片识别 |
| `airhust_complete_mission` | 课程提供的场地 world、模型与随机布置脚本 |

## 环境

- Ubuntu 20.04 + ROS Noetic
- PX4-Autopilot（SITL）、Gazebo 11
- 依赖：`pcl_ros`、`pcl_conversions`、`cv_bridge`、`mavros_msgs`、
  `opencv-contrib-python`、`ultralytics`
- 需要**两个** catkin 工作空间：本仓库 + 仿真环境（`simulation`、`livox_ros_driver2`）

## 编译

```bash
cd ~/airhust_mission_ws
bash tools/build.sh
```

`tools/build.sh` 会先 source 仿真工作空间（感知依赖 `livox_ros_driver2`），再编译并自检包与 launch。

## 运行

```bash
# 一键：仿真 + 点云链路 + 感知 + 视觉 + 任务节点
roslaunch mission_core mission.launch

# 参数
roslaunch mission_core mission.launch randomize:=false   # 固定布局
roslaunch mission_core mission.launch sim:=false         # 只起任务侧（接实机/已有仿真）
```

前置检查：

```bash
bash tools/check_env.sh     # 进程重复 / 磁盘余量 / 雷达模型完整性 / 模型名
bash tools/kill_all.sh      # 精确清理残留节点
```

## 参数

| 文件 | 内容 |
| --- | --- |
| `config/field.yaml` | 场地几何（起飞点、避障区、门/环/视觉区）、坐标系常量、阶段编号 |
| `config/avoidance.yaml` | 规划与速度参数（膨胀、前瞻、限速、APF、门/环穿越） |
| `config/grid.yaml` | 2D 栅格参数（分辨率、范围、膨胀 0.34 m、命中阈值） |

## 话题

| 话题 | 类型 | 方向 |
| --- | --- | --- |
| `/cloud_registered` | `sensor_msgs/PointCloud2` | 仿真 → 感知 |
| `/obstacle_grid` | `nav_msgs/OccupancyGrid` | 栅格 → 规划 |
| `/perception/avoid_angle`、`/avoid_dist` | `std_msgs/Float32` | 感知 → 控制 |
| `/perception/gate_center` | `geometry_msgs/Point` | 感知 → 控制 |
| `/perception/ring_pose` | `geometry_msgs/PoseStamped` | 感知 → 控制 |
| `/qr_result` | `mission_msgs/QrResult` | 视觉 → 控制 |
| `/target_image` | `mission_msgs/TargetPose` | 视觉 → 控制 |
| `/mission/phase` | `mission_msgs/Phase` | 控制 → 全员 |
| `/mavros/setpoint_raw/local` | `mavros_msgs/PositionTarget` | 控制 → 飞控 |

坐标约定与字段细节见 [接口约定](docs/接口约定.md)。

## 实测

| 项目 | 结果 |
| --- | --- |
| 避障段 | 10~13 s，到柱面最小 0.45 m |
| 穿门 + 跳关通道 + 穿环 | 全程自动，环心锁定误差 < 0.10 m |
| 二维码识别 | 与真值一致（置信度 1.0） |
| 降落 | 目标图中心误差 0.05~0.12 m |
| 全流程 | 约 130 s（仿真时间） |

## 坐标系

全项目统一使用**任务书坐标**（起飞点 (0.5, −4)）：

| 坐标系 | 换算 |
| --- | --- |
| Gazebo world | `task = world + (10, 0)` |
| odom（飞控） | `odom = task − (0.5, −4)` |

## 说明

场地 world、模型与随机布置脚本来自课程提供的 `airhust_complete_mission`；
其余节点（`mission_core`、`perception_pcl`、`perception_vision`、`mission_msgs`）为本队实现。
