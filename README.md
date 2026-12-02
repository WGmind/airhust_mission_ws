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
