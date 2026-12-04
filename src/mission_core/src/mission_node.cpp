// 第五关 mission_core：起飞 -> 避障(x 1->7) -> 悬停
// 障碍输入：团队约定的 /obstacle_grid（任务书坐标）
// 规划：A* + 视线简化；跟踪：前瞻纯跟踪 + 近距离斥力兜底 + 按净距限速
#include <ros/ros.h>

#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <mission_msgs/Phase.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Odometry.h>

#include <algorithm>
#include <clocale>
#include <cmath>
#include <string>

#include "coord.h"
#include "mission_core/astar.h"
#include "mission_core/controller.h"
#include "mission_core/grid_map.h"

namespace {

constexpr uint8_t PHASE_IDLE = 0;
constexpr uint8_t PHASE_TAKEOFF = 1;
constexpr uint8_t PHASE_AVOID = 2;
constexpr uint8_t PHASE_GATE = 3;
constexpr uint8_t PHASE_VISION = 4;
constexpr uint8_t PHASE_LAND = 5;
constexpr uint8_t PHASE_DONE = 6;

// type_mask：哪一位是 1，就表示"这个字段不参与控制"
constexpr uint16_t MASK_POS = 8 + 16 + 32 + 64 + 128 + 256 + 512 + 2048;
constexpr uint16_t MASK_VEL = 1 + 2 + 32 + 64 + 128 + 256 + 512 + 2048;

class MissionNode {
 public:
  MissionNode() : nh_(), pnh_("~") {
    nh_.param("coord/task_origin_x", cp_.task_origin_x, 0.5);
    nh_.param("coord/task_origin_y", cp_.task_origin_y, -4.0);
    nh_.param("coord/world_offset_x", cp_.world_offset_x, -10.0);

    nh_.param("avoidance/altitude", altitude_, 1.2);
    nh_.param("avoidance/goal_x", goal_task_.x, 7.5);
    nh_.param("avoidance/goal_y", goal_task_.y, -4.0);
    nh_.param("avoidance/control_rate", rate_hz_, 30.0);

    nh_.param("avoidance/lookahead", ctrl_.lookahead, ctrl_.lookahead);
    nh_.param("avoidance/goal_tol", ctrl_.goal_tol, ctrl_.goal_tol);
    nh_.param("avoidance/extra_inflation", extra_inflation_, 0.10);
    nh_.param("avoidance/grid_inflation", grid_inflation_, 0.25);
    nh_.param("avoidance/grid_res", half_cell_, 0.1);
    grid_inflation_ = std::max(0.0, grid_inflation_);
    half_cell_ *= 0.5;
    nh_.param("avoidance/clear_gain", clear_gain_, 0.15);
    nh_.param("avoidance/apf/R_out", ctrl_.R_out, ctrl_.R_out);
    nh_.param("avoidance/apf/R_in", ctrl_.R_in, ctrl_.R_in);
    nh_.param("avoidance/apf/p_R", ctrl_.p_R, ctrl_.p_R);
    nh_.param("avoidance/apf/p_r", ctrl_.p_r, ctrl_.p_r);
    nh_.param("avoidance/apf/k_att", ctrl_.k_att, ctrl_.k_att);
    nh_.param("avoidance/speed/v_max", ctrl_.v_max, ctrl_.v_max);
    nh_.param("avoidance/speed/v_min", ctrl_.v_min, ctrl_.v_min);
    nh_.param("avoidance/speed/k_clear", ctrl_.k_clear, ctrl_.k_clear);
    nh_.param("avoidance/speed/a_max", ctrl_.a_max, ctrl_.a_max);

    state_sub_ = nh_.subscribe("/mavros/state", 10, &MissionNode::onState, this);
    odom_sub_ = nh_.subscribe("/mavros/local_position/odom", 1, &MissionNode::onOdom, this);
    grid_sub_ = nh_.subscribe("/obstacle_grid", 1, &MissionNode::onGrid, this);

    sp_pub_ = nh_.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 10);
    phase_pub_ = nh_.advertise<mission_msgs::Phase>("/mission/phase", 10);

    ROS_INFO("mission_node: alt=%.2f goal=task(%.2f,%.2f) rate=%.0fHz",
             altitude_, goal_task_.x, goal_task_.y, rate_hz_);
  }

  void run() {
    ros::Rate rate(rate_hz_);
    while (ros::ok()) {
      ros::spinOnce();
      const ros::Time now = ros::Time::now();

      // 用实际循环间隔做 dt（clamp 到 [0.01, 0.2] s），循环偶发变慢时加速度限幅仍然正确
      if (!last_loop_time_.isZero()) {
        dt_ = std::min(0.2, std::max(0.01, (now - last_loop_time_).toSec()));
      }
      last_loop_time_ = now;

      if (!has_odom_) { rate.sleep(); continue; }

      if (!origin_set_) {
        origin_x_ = odom_.pose.pose.position.x;
        origin_y_ = odom_.pose.pose.position.y;
        origin_set_ = true;
        ROS_INFO("记录起飞点 odom(%.2f, %.2f)", origin_x_, origin_y_);
      }

      requestModeAndArm(now);

      switch (phase_) {
        case PHASE_IDLE: doIdle(); break;
        case PHASE_TAKEOFF: doTakeoff(now); break;
        case PHASE_AVOID: doAvoid(now); break;
        case PHASE_DONE:
        default: doHold(); break;
      }

      if ((now - last_phase_pub_).toSec() > 0.1) {
        publishPhase();
        last_phase_pub_ = now;
      }
      if ((now - last_log_).toSec() > 1.0) {
        logStatus(now);
        last_log_ = now;
      }
      rate.sleep();
    }
  }

 private:
  void onState(const mavros_msgs::State::ConstPtr& msg) { state_ = *msg; }

  void onOdom(const nav_msgs::Odometry::ConstPtr& msg) {
    odom_ = *msg;
    has_odom_ = true;
    last_odom_time_ = ros::Time::now();
  }

  void onGrid(const nav_msgs::OccupancyGrid::ConstPtr& msg) {
    // 只算一次距离场；安全距离 clear 在规划/控制时作为参数传入
    grid_.fromMsg(*msg);
    has_grid_ = true;
  }

  void requestModeAndArm(const ros::Time& now) {
    if (!state_.connected) return;
    if (state_.mode != "OFFBOARD") {
      if ((now - last_req_).toSec() > 3.0) {
        mavros_msgs::SetMode srv;
        srv.request.custom_mode = "OFFBOARD";
        if (set_mode_client_.call(srv) && srv.response.mode_sent) {
          ROS_INFO("请求 OFFBOARD");
        }
        last_req_ = now;
      }
    } else if (!state_.armed) {
      if ((now - last_arm_).toSec() > 3.0) {
        mavros_msgs::CommandBool srv;
        srv.request.value = true;
        if (arming_client_.call(srv) && srv.response.success) {
          ROS_INFO("请求解锁");
        }
        last_arm_ = now;
      }
    }
  }

  void doIdle() {
    publishHold(origin_x_, origin_y_, altitude_);
    if (state_.mode == "OFFBOARD" && state_.armed) {
      phase_ = PHASE_TAKEOFF;
      stable_since_ = ros::Time(0);
      ROS_INFO("已解锁并进入 OFFBOARD，开始起飞");
    }
  }

  void doTakeoff(const ros::Time& now) {
    publishHold(origin_x_, origin_y_, altitude_);
    if (std::fabs(odom_.pose.pose.position.z - altitude_) < 0.15) {
      if (stable_since_.isZero()) stable_since_ = now;
      if ((now - stable_since_).toSec() > 0.8) {
        phase_ = PHASE_AVOID;
        takeoff_done_ = now;
        ROS_INFO("到达 %.2f m，进入避障阶段", altitude_);
      }
    } else {
      stable_since_ = ros::Time(0);
    }
  }

  void doAvoid(const ros::Time& now) {
    const double tx = odom_.pose.pose.position.x + cp_.task_origin_x;
    const double ty = odom_.pose.pose.position.y + cp_.task_origin_y;

    if (!has_grid_ || !grid_.ready) {
      publishHold(odom_.pose.pose.position.x, odom_.pose.pose.position.y, altitude_);
      if ((now - last_plan_).toSec() > 1.0) {
        ROS_WARN("等待 /obstacle_grid ...");
        last_plan_ = now;
      }
      return;
    }

    // odom 断流时不拿旧位姿继续控制
    if ((now - last_odom_time_).toSec() > 0.3) {
      publishHold(odom_.pose.pose.position.x, odom_.pose.pose.position.y, altitude_);
      ROS_WARN_THROTTLE(1.0, "odom 超时 %.2f s，保持位置", (now - last_odom_time_).toSec());
      return;
    }

    const mission::Pt pos{tx, ty};

    if (!planned_ && (now - last_plan_).toSec() > 1.0) {
      last_plan_ = now;
      planPath(tx, ty);
    }

    if (!planned_) {
      publishHold(odom_.pose.pose.position.x, odom_.pose.pose.position.y, altitude_);
      return;
    }

    // 几个口径分开记：
    //   d_raw      : 到最近占用格（栅格已按 grid_inflation_ 膨胀）的距离
    //   d_signed   : d_raw - active_clear_，<0 表示已进入规划时留的安全余量（判据用，不 clamp）
    //   d_boundary : 到"安全边界"的距离（扣掉半格量化误差）
    //   d_surface  : 到障碍物表面的距离（边界 + 膨胀量）
    const double d_raw = static_cast<double>(grid_.distAt(tx, ty));
    const double d_signed = d_raw - active_clear_;
    const double d_boundary = std::max(0.0, d_raw - half_cell_);
    min_boundary_ = std::min(min_boundary_, d_boundary);
    min_surface_  = std::min(min_surface_,  d_boundary + grid_inflation_);

    // 每个控制周期都评估"坏"，只在动作上加 0.4 s 闸门 + 连续 3 次迟滞
    const double dev = distToPath(pos);
    // 判据用有符号净距：d_signed=0 就是规划时留的余量边界，路径本身贴着它走，
    // 因此留 5 cm 死区，避免跟踪噪声每周期都触发重规划；真正吃掉余量才重算。
    const bool bad = (d_signed < -0.3 * active_clear_) || (dev > 0.8);
    replan_cnt_ = bad ? replan_cnt_ + 1 : 0;
    if (replan_cnt_ >= 3 && (now - last_plan_).toSec() > 0.4) {
      replan_cnt_ = 0;
      last_plan_ = now;
      ROS_WARN("重规划：d_raw=%.2f d_signed=%.2f dev=%.2f", d_raw, d_signed, dev);
      planPath(tx, ty);
    }

    double vx = 0.0, vy = 0.0;
    follower_.step(grid_, pos, dt_, ctrl_, active_clear_, vx, vy);
    publishVel(vx, vy, altitude_);

    // 到达判定只认固定目标点：不依赖路径末端，终点被重规划挪动也不会误判
    const bool at_goal =
        std::hypot(tx - goal_task_.x, ty - goal_task_.y) < ctrl_.goal_tol;
    if (at_goal || tx >= goal_task_.x - 0.1) {
      phase_ = PHASE_DONE;
      // 锁定悬停点：停在目标点，而不是每周期追着当前位置跑
      hold_x_ = goal_task_.x - cp_.task_origin_x;
      hold_y_ = goal_task_.y - cp_.task_origin_y;
      hold_latched_ = true;
      ROS_INFO("穿越完成：task x=%.2f，用时 %.1f s | 到安全边界最小 %.2f m，到障碍表面最小 %.2f m",
               tx, (now - takeoff_done_).toSec(), min_boundary_, min_surface_);
    }
  }

  double distToPath(const mission::Pt& p) const {
    if (path_.empty()) return 1e9;
    if (path_.size() == 1) {
      return std::hypot(path_[0].x - p.x, path_[0].y - p.y);
    }
    double best = 1e9;
    for (size_t i = 0; i + 1 < path_.size(); ++i) {
      const double ax = path_[i].x, ay = path_[i].y;
      const double dx = path_[i + 1].x - ax, dy = path_[i + 1].y - ay;
      const double L2 = dx * dx + dy * dy;
      double t = (L2 > 1e-12) ? ((p.x - ax) * dx + (p.y - ay) * dy) / L2 : 0.0;
      t = std::max(0.0, std::min(1.0, t));
      best = std::min(best, std::hypot(p.x - (ax + t * dx), p.y - (ay + t * dy)));
    }
    return best;
  }

  void planPath(double tx, double ty) {
    const mission::Pt start{tx, ty};
    // 三级兜底：正常安全距离 -> 一半 -> 只信感知栅格本身
    const double floor_clear = std::min(0.05, extra_inflation_);
    const double tries[3] = {extra_inflation_, extra_inflation_ * 0.5, floor_clear};
    for (int k = 0; k < 3; ++k) {
      const double clear = tries[k];
      const std::vector<mission::Pt> raw =
          mission::planAStar(grid_, start, goal_task_, clear,
                             static_cast<float>(clear_gain_));
      if (raw.empty()) continue;

      // 终点格被噪声占据时 nearestFree 可能把它挪远，超过 0.6 m 一律不接受
      if (std::hypot(raw.back().x - goal_task_.x, raw.back().y - goal_task_.y) > 0.6) {
        ROS_WARN("终点格偏移过远（clear=%.2f），跳过", clear);
        continue;
      }

      if (k > 0)
        ROS_WARN("A* 降级：clear=%.2f（第 %d 级）", clear, k + 1);
      path_ = mission::smoothPath(grid_, raw, clear);
      follower_.setPath(path_);
      active_clear_ = clear;
      planned_ = true;

      double len = 0.0;
      for (size_t i = 1; i < path_.size(); ++i) {
        len += std::hypot(path_[i].x - path_[i - 1].x, path_[i].y - path_[i - 1].y);
      }
      // 路径上的最小净距（到占用边界）：太小说明这条路径是"钻缝"的，运行时容易蹭柱
      double min_d = 1e9;
      for (size_t i = 1; i < path_.size(); ++i) {
        for (int k = 0; k <= 10; ++k) {
          const double t = k / 10.0;
          const double px = path_[i - 1].x + t * (path_[i].x - path_[i - 1].x);
          const double py = path_[i - 1].y + t * (path_[i].y - path_[i - 1].y);
          min_d = std::min(min_d, static_cast<double>(grid_.distAt(px, py)));
        }
      }
      ROS_INFO("A* 完成（clear=%.2f）：%zu 个原始点 -> %zu 个航点，路径长 %.2f m，路径最小净距 %.2f m",
               clear, raw.size(), path_.size(), len, min_d);
      for (size_t i = 0; i < path_.size(); ++i) {
        ROS_INFO("  wp%zu: task(%.2f, %.2f)", i, path_[i].x, path_[i].y);
      }
      return;
    }
    ROS_ERROR("A* 三次尝试均无解（start task %.2f, %.2f）", tx, ty);
  }

  void doHold() {
    if (hold_latched_) {
      publishHold(hold_x_, hold_y_, altitude_);
    } else {
      publishHold(odom_.pose.pose.position.x, odom_.pose.pose.position.y, altitude_);
    }
  }

  void publishHold(double x, double y, double z) {
    mavros_msgs::PositionTarget sp;
    sp.header.stamp = ros::Time::now();
    sp.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
    sp.type_mask = MASK_POS;
    sp.position.x = x;
    sp.position.y = y;
    sp.position.z = z;
    sp.yaw = 0.0;
    sp_pub_.publish(sp);
  }

  void publishVel(double vx, double vy, double z) {
    mavros_msgs::PositionTarget sp;
    sp.header.stamp = ros::Time::now();
    sp.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
    sp.type_mask = MASK_VEL;
    sp.velocity.x = vx;
    sp.velocity.y = vy;
    sp.position.z = z;
    sp.yaw = 0.0;
    last_vx_ = vx;
    last_vy_ = vy;
    sp_pub_.publish(sp);
  }

  void publishPhase() {
    mission_msgs::Phase msg;
    msg.header.stamp = ros::Time::now();
    msg.header.frame_id = "map";
    msg.phase = phase_;
    switch (phase_) {
      case PHASE_IDLE: msg.note = "idle"; break;
      case PHASE_TAKEOFF: msg.note = "takeoff"; break;
      case PHASE_AVOID: msg.note = "avoid"; break;
      case PHASE_DONE: msg.note = "avoid_done"; break;
      default: msg.note = "other"; break;
    }
    phase_pub_.publish(msg);
  }

  void logStatus(const ros::Time& now) {
    const double tx = odom_.pose.pose.position.x + cp_.task_origin_x;
    const double ty = odom_.pose.pose.position.y + cp_.task_origin_y;
    const double d = grid_.ready
                         ? static_cast<double>(grid_.distAt(tx, ty)) - active_clear_
                         : -1.0;
    ROS_INFO("[phase %u] task(%.2f, %.2f) z=%.2f d_signed=%.2f v=(%.2f, %.2f)",
             phase_, tx, ty, odom_.pose.pose.position.z, d,
             last_vx_, last_vy_);
    (void)now;
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Subscriber state_sub_, odom_sub_, grid_sub_;
  ros::Publisher sp_pub_, phase_pub_;
  ros::ServiceClient set_mode_client_ = nh_.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");
  ros::ServiceClient arming_client_ = nh_.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");

  mavros_msgs::State state_;
  nav_msgs::Odometry odom_;
  bool has_odom_ = false;
  bool has_grid_ = false;

  mission::GridMap grid_;
  mission::PathFollower follower_;
  mission::ControllerParams ctrl_;
  CoordParams cp_;
  mission::Pt goal_task_{7.5, -4.0};

  double altitude_ = 1.2;
  double rate_hz_ = 30.0;
  double extra_inflation_ = 0.15;
  double clear_gain_ = 0.30;
  double active_clear_ = 0.15;   // 当前路径实际使用的安全距离
  int replan_cnt_ = 0;           // 重规划迟滞计数
  double dt_ = 1.0 / 30.0;       // 实际循环间隔
  std::vector<mission::Pt> path_;
  bool planned_ = false;

  double origin_x_ = 0.0, origin_y_ = 0.0;
  bool origin_set_ = false;
  double hold_x_ = 0.0, hold_y_ = 0.0;
  bool hold_latched_ = false;

  uint8_t phase_ = PHASE_IDLE;
  double min_clear_ = 1e9;        // 旧口径，保留兼容
  double min_boundary_ = 1e9;     // 到安全边界的最小距离 [m]
  double min_surface_ = 1e9;      // 到障碍表面的最小距离 [m]
  double grid_inflation_ = 0.25;  // 感知栅格里烘焙的膨胀量 [m]
  double half_cell_ = 0.05;       // 栅格半格补偿 [m]，读参数后按 res/2 更新
  double last_vx_ = 0.0, last_vy_ = 0.0;

  ros::Time last_req_, last_arm_, last_phase_pub_, last_log_, last_plan_, stable_since_;
  ros::Time takeoff_done_;
  ros::Time last_odom_time_, last_loop_time_;
};

}  // namespace

int main(int argc, char** argv) {
  setlocale(LC_ALL, "");
  ros::init(argc, argv, "mission_node");
  MissionNode node;
  node.run();
  return 0;
}
