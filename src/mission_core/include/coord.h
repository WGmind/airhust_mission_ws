#pragma once

// ============================================================
// 坐标系约定（详见 docs/接口约定.md）
//
// 1) 任务书坐标（全项目公共语言）
//    原点 = 场地左上角，x 0~17，y 0~-8
//    起飞点 (0.5, -4)，机头朝 +x
//
// 2) Gazebo world（仿真真值、点云）
//    world = 任务书 + (world_offset_x, 0)，其中 world_offset_x = -10
//    例：起飞点 (0.5,-4) -> world (-9.5,-4)，与 launch 的 x/y 参数一致
//
// 3) odom（EKF 局部系，飞控 setpoint 用的就是它）
//    odom = 任务书 - (task_origin_x, task_origin_y)
//    例：起飞点 -> odom (0,0)
//
// 规则：所有节点对外发布/接收一律用【任务书坐标】，
//      只在两个边界做换算：
//        - 订阅点云（world）时：world -> task
//        - 发 setpoint（odom）时：task -> odom
// ============================================================

struct CoordParams
{
  double task_origin_x = 0.5;    // 起飞点在任务书坐标里的 x [m]
  double task_origin_y = -4.0;   // 起飞点在任务书坐标里的 y [m]
  double world_offset_x = -10.0; // world_x = task_x + world_offset_x [m]
};

// ---------- world <-> task ----------
inline void worldToTask(double wx, double wy, double& tx, double& ty, const CoordParams& p)
{
  tx = wx - p.world_offset_x;
  ty = wy;
}

inline void taskToWorld(double tx, double ty, double& wx, double& wy, const CoordParams& p)
{
  wx = tx + p.world_offset_x;
  wy = ty;
}

// ---------- task <-> odom ----------
inline void taskToOdom(double tx, double ty, double& ox, double& oy, const CoordParams& p)
{
  ox = tx - p.task_origin_x;
  oy = ty - p.task_origin_y;
}

inline void odomToTask(double ox, double oy, double& tx, double& ty, const CoordParams& p)
{
  tx = ox + p.task_origin_x;
  ty = oy + p.task_origin_y;
}
