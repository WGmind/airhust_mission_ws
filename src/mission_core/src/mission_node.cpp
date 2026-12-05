// 第五关 mission_core：起飞 -> 避障 -> 穿门/穿环 -> 视觉识别 -> 降落
//
// 主程序结构参考关2的 template.cpp：
//   - 全局 mission_num / if_debug / err_max，主循环用 switch 推进任务；
//   - 起飞段先在原地升到 ALTITUDE，稳定后再进入任务；
//   - 算法部分仍然放在 mission::GridMap / PathFollower / A* 里（类保留）。
//
// 坐标系：任务书坐标（x 0~17, y 0~-8）是公共语言；
//         发 setpoint 前统一 task -> odom（起飞点 (0.5,-4)）。
//
// 输入：
//   /obstacle_grid                 避障栅格（任务书坐标）
//   /perception/gate_center        门洞中心（任务书坐标）
//   /perception/ring_pose          环心（任务书坐标）
//   /qr_result                     二维码识别结果（视觉队友）
//   /target_image                  目标图片位姿（视觉队友）
// 输出：
//   /mavros/setpoint_raw/local     控制指令
//   /mission/phase                 当前阶段（10 Hz）
#include <ros/ros.h>

#include <gazebo_msgs/ModelStates.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/PoseStamped.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <mission_msgs/Phase.h>
#include <mission_msgs/QrResult.h>
#include <mission_msgs/TargetPose.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Odometry.h>
#include <std_msgs/String.h>

#include <algorithm>
#include <clocale>
#include <array>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <string>
#include <vector>

#include "coord.h"
#include "mission_core/astar.h"
#include "mission_core/controller.h"
#include "mission_core/grid_map.h"

using std::cout;
using std::endl;

// ==================== 全局变量定义 ====================
int mission_num = 0;      // 当前任务阶段，与 /mission/phase 的编号一致
float if_debug = 1;       // 1: 自动切 OFFBOARD / 解锁；0: 等遥控器切
float err_max = 0.2;      // 到点判据 [m]
float ALTITUDE = 1.2f;    // 巡航高度 [m]

// 飞控状态、里程计（和关2 template 一样，回调里只存数据）
mavros_msgs::State current_state;
nav_msgs::Odometry local_pos;
ros::Time last_odom_time;

void state_cb(const mavros_msgs::State::ConstPtr& msg) { current_state = *msg; }

void local_pos_cb(const nav_msgs::Odometry::ConstPtr& msg) {
  local_pos = *msg;
  last_odom_time = ros::Time::now();
}

void print_param() {
  std::cout << "=== 控制参数 ===" << std::endl;
  std::cout << "err_max: " << err_max << std::endl;
  std::cout << "ALTITUDE: " << ALTITUDE << std::endl;
  std::cout << "if_debug: " << if_debug << std::endl;
  if (if_debug == 1) cout << "自动offboard" << std::endl;
  else cout << "遥控器offboard" << std::endl;
}

namespace {

// 阶段编号（与 docs/接口约定.md 一致）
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

}  // namespace

// ==================== 任务类 ====================
// 把算法和阶段状态收在一起；main() 只负责和 template.cpp 一样的调度。
class Mission {
 public:
  Mission(ros::NodeHandle& nh, ros::NodeHandle& pnh) : nh_(nh), pnh_(pnh) {
    // ---------- 参数读取 ----------
    nh_.param("coord/task_origin_x", cp_.task_origin_x, 0.5);
    nh_.param("coord/task_origin_y", cp_.task_origin_y, -4.0);
    nh_.param("coord/world_offset_x", cp_.world_offset_x, -10.0);

    nh_.param("avoidance/altitude", altitude_, static_cast<double>(ALTITUDE));
    ALTITUDE = static_cast<float>(altitude_);
    nh_.param("avoidance/goal_x", goal_task_.x, 7.5);
    nh_.param("avoidance/goal_y", goal_task_.y, -4.0);

    nh_.param("avoidance/lookahead", ctrl_.lookahead, ctrl_.lookahead);
    nh_.param("avoidance/goal_tol", ctrl_.goal_tol, ctrl_.goal_tol);
    nh_.param("avoidance/extra_inflation", extra_inflation_, 0.15);
    nh_.param("grid/inflation", grid_inflation_, 0.34);   // 与 config/grid.yaml 同一来源
    nh_.param("avoidance/grid_res", half_cell_, 0.1);
    grid_inflation_ = std::max(0.0, grid_inflation_);
    half_cell_ *= 0.5;
    nh_.param("avoidance/clear_gain", clear_gain_, 0.30);
    nh_.param("avoidance/apf/R_out", ctrl_.R_out, ctrl_.R_out);
    nh_.param("avoidance/apf/R_in", ctrl_.R_in, ctrl_.R_in);
    nh_.param("avoidance/apf/p_R", ctrl_.p_R, ctrl_.p_R);
    nh_.param("avoidance/apf/p_r", ctrl_.p_r, ctrl_.p_r);
    nh_.param("avoidance/apf/k_att", ctrl_.k_att, ctrl_.k_att);
    nh_.param("avoidance/apf/k_tangent",ctrl_.k_tangent, ctrl_.k_tangent);
    nh_.param("avoidance/speed/v_max", ctrl_.v_max, ctrl_.v_max);
    nh_.param("avoidance/speed/v_min", ctrl_.v_min, ctrl_.v_min);
    nh_.param("avoidance/speed/k_clear", ctrl_.k_clear, ctrl_.k_clear);
    nh_.param("avoidance/speed/a_max", ctrl_.a_max, ctrl_.a_max);

    // 穿门 / 穿环：默认走环（门区在 y 0~-3，环区在 y -3~-6，
    // 避障结束后飞机就在 y≈-4，离环更近）
    pnh_.param<std::string>("gate/mode", gate_mode_, "ring");
    nh_.param("gate/timeout", gate_timeout_, 5.0);
    nh_.param("gate/v_max", gate_vmax_, 0.35);
    nh_.param("gate/lat_damping", lat_kd_, 0.7);
    nh_.param("gate/retry_step1", retry_step1_, 0.06);
    nh_.param("gate/retry_step2", retry_step2_, 0.12);
    nh_.param("gate/v_cross", v_cross_, 0.16);
    nh_.param("gate/tol_align", tol_align_, 0.10);

    // 视觉：队友代码未到之前，仿真里可以用真值把全流程跑通
    pnh_.param("vision/use_sim_truth", use_sim_truth_, false);
    pnh_.param("vision/qr_x", qr_x_, 13.5);
    pnh_.param("gate/both", do_both_, true);
    pnh_.param("vision/search_x", search_x_, 15.5);   // 图区搜索点（任务书坐标）
    pnh_.param("vision/search_y", search_y_, -4.0);
    pnh_.param("vision/qr_y", qr_y_, -4.0);
    pnh_.param("vision/image_x", image_x_, 15.5);
    pnh_.param("vision/wait", vision_wait_, 3.0);

    // ---------- 订阅 ----------
    grid_sub_ = nh_.subscribe("/obstacle_grid", 1, &Mission::onGrid, this);
    gate_sub_ = nh_.subscribe("/perception/gate_center", 1, &Mission::onGate, this);
    ring_sub_ = nh_.subscribe("/perception/ring_pose", 1, &Mission::onRing, this);
    qr_sub_ = nh_.subscribe("/qr_result", 1, &Mission::onQrResult, this);
    qr_truth_sub_ = nh_.subscribe("/mission/qr_text", 1, &Mission::onQrTruth, this);
    target_sub_ = nh_.subscribe("/target_image", 1, &Mission::onTargetImage, this);
    model_sub_ = nh_.subscribe("/gazebo/model_states", 1, &Mission::onModelStates, this);

    // ---------- 发布 ----------
    phase_pub_ = nh_.advertise<mission_msgs::Phase>("/mission/phase", 10);

    // ---------- 服务 ----------
    set_mode_client_ = nh_.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");

    setpoint_.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
    setpoint_.yaw = 0.0;

    ROS_INFO("mission_node: alt=%.2f avoid_goal=task(%.2f,%.2f) gate=%s sim_truth=%d",
             altitude_, goal_task_.x, goal_task_.y, gate_mode_.c_str(),
             static_cast<int>(use_sim_truth_));
  }

  const mavros_msgs::PositionTarget& setpoint() const { return setpoint_; }

  // ---------- 起飞：原地升到 ALTITUDE，稳定悬停 3 秒 ----------
  bool takeoffStep(const ros::Time& now) {
    // 起飞点固定悬停，不要追着当前位置跑，否则会慢慢漂离 H 标
    publishHoldTask(cp_.task_origin_x, cp_.task_origin_y, altitude_);

    if (local_pos.header.stamp.isZero()) return false;

    if (std::fabs(curOdomZ() - altitude_) < 0.15) {
      if (takeoff_stable_.isZero()) takeoff_stable_ = now;
      if ((now - takeoff_stable_).toSec() >= 3.0) {
        ROS_INFO("到达 %.2f m 并稳定悬停 3 s", altitude_);
        takeoff_done_ = now;
        return true;
      }
    } else {
      takeoff_stable_ = ros::Time(0);
    }
    return false;
  }

  // ---------- 避障：A* + 纯跟踪 ----------
  bool avoidStep(const ros::Time& now) {
    const double tx = curTaskX();
    const double ty = curTaskY();

    if (!grid_.ready) {
      // 栅格还没起来：先回起飞点上方等，避免在墙边漂
      publishHoldTask(cp_.task_origin_x, cp_.task_origin_y, altitude_);
      ROS_WARN_THROTTLE(1.0, "等待 /obstacle_grid ...");
      return false;
    }

    // odom 断流时不拿旧位姿继续控制
    if ((now - last_odom_time).toSec() > 0.3) {
      publishHoldTask(tx, ty, altitude_);
      ROS_WARN_THROTTLE(1.0, "odom 超时 %.2f s，保持位置",
                        (now - last_odom_time).toSec());
      return false;
    }

    const mission::Pt pos{tx, ty};

    if (!planned_ && (now - last_plan_).toSec() > 1.0) {
      last_plan_ = now;
      planPath(tx, ty);
    }

    if (!planned_) {
      publishHoldTask(tx, ty, altitude_);
      return false;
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
    min_surface_ = std::min(min_surface_, d_boundary + grid_inflation_);

    // 每个控制周期都评估"坏"，只在动作上加 0.4 s 闸门 + 连续 3 次迟滞
    const double dev = distToPath(pos);
    // 判据用有符号净距：d_signed=0 就是规划时留的余量边界，路径本身贴着它走，
    // 因此留 5 cm 死区，避免跟踪噪声每周期都触发重规划；真正吃掉余量才重算。
    // 起飞区 x<1.0 离左墙只有 0.5 m，膨胀后天然贴着边界，这里不按净距重规划。
    const bool start_zone = (tx < 1.0);
    const bool bad = (!start_zone && (d_signed < -0.05)) || (dev > 0.8);
    replan_cnt_ = bad ? replan_cnt_ + 1 : 0;
    if (replan_cnt_ >= 3 && (now - last_plan_).toSec() > 0.4) {
      replan_cnt_ = 0;
      last_plan_ = now;
      ROS_WARN("重规划：d_raw=%.2f d_signed=%.2f dev=%.2f", d_raw, d_signed, dev);
      planPath(tx, ty);
    }

    double vx = 0.0, vy = 0.0;
    follower_.step(grid_, pos, dt_, ctrl_, active_clear_, vx, vy);
    publishVelTask(vx, vy, altitude_);

    // 到达判定只认固定目标点：不依赖路径末端，终点被重规划挪动也不会误判
    const bool at_goal =
        std::hypot(tx - goal_task_.x, ty - goal_task_.y) < ctrl_.goal_tol;
    if (at_goal || tx >= goal_task_.x - 0.1) {
      ROS_INFO("穿越避障区完成：task x=%.2f，用时 %.1f s | 到安全边界最小 %.2f m，到障碍表面最小 %.2f m",
               tx, (now - takeoff_done_).toSec(), min_boundary_, min_surface_);
      // 清掉避障路径，后面的阶段不再用 A*
      planned_ = false;
      path_.clear();
      follower_.reset();
      return true;
    }

    // 速度指令≈0 但还没到目标：多半是拐角处前瞻点被膨胀格挡住、
    // 引力退化成 0，而 dev/d_signed 又都没到重规划阈值。
    // 连续 1 s 几乎不动，就按当前位置重规划一次，避免永久悬停。
    if (std::hypot(vx, vy) < 0.05) {
      if (stuck_since_.isZero()) stuck_since_ = now;
      if ((now - stuck_since_).toSec() > 1.0) {
        stuck_since_ = now;
        ROS_WARN("避障速度指令≈0（d_signed=%.2f dev=%.2f），按当前位置重规划脱困",
                 d_signed, dev);
        planPath(tx, ty);
      }
    } else {
      stuck_since_ = ros::Time(0);
    }
    return false;
  }

  // ---------- 穿门 / 穿环 ----------
  bool gateStep(const ros::Time& now) {
    if (!gate_started_) {
      gate_started_ = true;
      gate_enter_time_ = now;
      gate_stage_ = 0;
      gate_phase_ = "door";
      ROS_INFO("进入穿门阶段（门+环双倍分：%s）", do_both_ ? "开" : "关");
    }

    if (gate_phase_ == "door") {
      if (doorStep(now)) {
        if (!do_both_) return true;
        ROS_INFO("穿门完成，经跳关通道回去穿环");
        gate_phase_ = "bypass";
        bypass_stage_ = 0;
        bypass_start_ = now;
      }
      return false;
    }

    if (gate_phase_ == "bypass") {
      if (bypassStep(now)) {
        gate_phase_ = "ring";
        ring_stage_ = 0;
        ring_wait_start_ = now;
        ROS_INFO("回到穿环区，开始找环");
      } else if ((now - bypass_start_).toSec() > 90.0) {
        ROS_WARN("绕行超时，跳过穿环直接去视觉区");
        return true;
      }
      return false;
    }

    // ring
    if (ringStep(now)) return true;
    return false;
  }

  // 从门后（x>12）沿 y=-7 的跳关通道退回 x<8，再北上到环的 y
  bool bypassStep(const ros::Time& now) {
    const double ry = (ring_valid_ && (now - ring_stamp_).toSec() < 30.0) ? ring_det_y_ : -4.6;
    switch (bypass_stage_) {
      case 0:
        if (gotoTask(12.6, -7.0, altitude_, 0.45, 0.35, now, 0.3)) {
          bypass_stage_ = 1;
          ROS_INFO("进入跳关通道 task(12.6, -7.0)");
        }
        break;
      case 1:
        if (gotoTask(7.5, -7.0, altitude_, 0.35, 0.20, now, 0.3)) {
          bypass_stage_ = 2;
          ROS_INFO("沿通道退到 task(7.5, -7.0)");
        }
        break;
      case 2:
        // 缝隙在 y=-6.1、x=7~8 之间（宽 1 m）：先在 x=7.5 把 y 顶过墙，
        // 再横移到环的 y，避免斜着切过墙角
        if (gotoTask(7.5, -6.2, altitude_, 0.25, 0.15, now, 0.3)) {
          bypass_stage_ = 3;
          ROS_INFO("穿出缝隙 task(7.5, -6.2)");
        }
        break;
      case 3:
        if (gotoTask(7.5, ry, altitude_, 0.30, 0.20, now, 0.3)) {
          ROS_INFO("北上到环的 y=%.2f", ry);
          return true;
        }
        break;
    }
    return false;
  }

  // ---------- 视觉：二维码 -> 目标图片 ----------
  bool visionStep(const ros::Time& now) {
    if (!vision_started_) {
      vision_started_ = true;
      vision_stage_ = 0;
      vision_stage_time_ = now;
      ROS_INFO("进入视觉识别阶段");
    }

    switch (vision_stage_) {
      // 1) 飞到二维码上方
      case 0:
        if (gotoTask(qr_x_, qr_y_, altitude_, 0.7, 0.25, now, 0.3)) {
          vision_stage_ = 1;
          vision_arrive_ = now;
          ROS_INFO("到达二维码上方 task(%.2f, %.2f)，等待识别结果", qr_x_, qr_y_);
        }
        break;

      // 2) 等二维码内容：优先 /qr_result，仿真期可退到 /mission/qr_text
      case 1: {
        publishHoldTask(qr_x_, qr_y_, altitude_);
        // 识别结果是一次性的，30 s 内都算有效（防止用到上一局的旧消息）
        if (qr_result_valid_ && validText(qr_text_) &&
            (now - qr_stamp_).toSec() < 30.0) {
          qr_answer_ = qr_text_;
        } else if (use_sim_truth_ && qr_truth_valid_ && validText(qr_truth_) &&
                   (now - vision_arrive_).toSec() > vision_wait_) {
          qr_answer_ = qr_truth_;
          ROS_WARN_ONCE("视觉节点未发 /qr_result，仿真期用 /mission/qr_text 真值：%s",
                        qr_answer_.c_str());
        }
        if (!qr_answer_.empty()) {
          ROS_INFO("二维码内容：%s", qr_answer_.c_str());
          vision_stage_ = 2;
          vision_stage_time_ = now;
          resolveTargetImage();
        }
        break;
      }

      // 3) 飞到目标图片上方
      case 2: {
        if (!target_resolved_) {
          // 图在三张里随机分布：沿 y=-2/-4/-6 逐个"到点 + 悬停 3 s"，
          // 悬停是为了让视觉拿到清晰、居中的画面；稳定后仍没结果就换下一个点。
          search_y_ = -2.0 - 2.0 * scan_idx_;
          if (gotoTask(search_x_, search_y_, altitude_, 0.6, 0.15, now, 3.0)) {
            ROS_INFO("图区 task(%.1f, %.1f) 看过了，换下一个点", search_x_, search_y_);
            scan_idx_ = (scan_idx_ + 1) % 3;
            vision_stage_time_ = now;
          } else {
            ROS_INFO_THROTTLE(2.0, "飞向/悬停于图区 task(%.1f, %.1f)",
                              search_x_, search_y_);
          }
          // /target_image 可能晚到；没有就按参数用仿真真值兜底
          if ((now - last_target_try_).toSec() > 0.5) {
            last_target_try_ = now;
            resolveTargetImage();
          }
          if (!target_resolved_) {
            ROS_WARN_THROTTLE(2.0, "等待目标图片位姿 /target_image ...");
            break;
          }
        }
        // 先到目标附近，再用低速+紧容差收敛，确保落在垫子中心附近
        if (!gotoTask(target_x_, target_y_, altitude_, 0.5, 0.15, now, 0.5)) {
          break;
        }
        if (!gotoTask(target_x_, target_y_, altitude_, 0.20, 0.08, now, 1.2)) {
          const double ex = target_x_ - curTaskX();
          const double ey = target_y_ - curTaskY();
          ROS_INFO_THROTTLE(1.0, "降落前微调：err=(%.2f, %.2f) m", ex, ey);
          break;
        }
        land_x_ = target_x_;
        land_y_ = target_y_;
        ROS_INFO("到达目标图片上方 task(%.2f, %.2f)（误差 %.2f m），准备降落",
                 land_x_, land_y_,
                 std::hypot(target_x_ - curTaskX(), target_y_ - curTaskY()));
        return true;
        break;
      }
    }
    return false;
  }

  // ---------- 降落 ----------
  bool landStep(const ros::Time& now) {
    if (!land_started_) {
      land_started_ = true;
      land_enter_time_ = now;
      land_request_time_ = ros::Time(0);
      ROS_INFO("在 task(%.2f, %.2f) 上方准备 AUTO.LAND", land_x_, land_y_);
    }

    // 切模式之前先压在图片正上方。gotoTask 是速度控制，到点时可能还带
    // 0.2~0.3 m/s 的残余速度；若立刻 AUTO.LAND，PX4 会带着这段速度落地，
    // 实测会偏出图片中心 0.3 m。这里改用位置保持，等速度降下来再切模式。
    publishHoldTask(land_x_, land_y_, altitude_);

    const double hspeed = std::hypot(local_pos.twist.twist.linear.x,
                                     local_pos.twist.twist.linear.y);
    const double held = (now - land_enter_time_).toSec();
    const bool settled = held > 1.5 && hspeed < 0.12;
    // 兜底：位置/速度反馈异常时，最多等 5 s 也必须落下去
    if ((settled || held > 5.0) && (now - land_request_time_).toSec() > 2.0) {
      mavros_msgs::SetMode srv;
      srv.request.custom_mode = "AUTO.LAND";
      if (set_mode_client_.call(srv) && srv.response.mode_sent) {
        ROS_INFO("请求 AUTO.LAND");
      } else {
        ROS_WARN_THROTTLE(2.0, "AUTO.LAND 请求失败（当前模式 %s）",
                          current_state.mode.c_str());
      }
      land_request_time_ = now;
    }

    if (!current_state.armed) {
      ROS_INFO("飞控已上锁，降落完成");
      return true;
    }
    if (curOdomZ() < 0.12) {
      if (land_low_time_.isZero()) land_low_time_ = now;
      if ((now - land_low_time_).toSec() > 2.0) {
        ROS_INFO("高度低于 0.12 m，降落完成");
        return true;
      }
    } else {
      land_low_time_ = ros::Time(0);
    }
    return false;
  }

  void doneStep(const ros::Time& now) {
    (void)now;
    if (!done_logged_) {
      done_logged_ = true;
      ROS_INFO("========== 第五关全流程完成 ==========");
    }
  }

  // ---------- 阶段发布 / 日志 ----------
  void publishPhase(int phase) {
    const ros::Time now = ros::Time::now();
    if (!last_phase_pub_.isZero() && (now - last_phase_pub_).toSec() < 0.1) return;
    last_phase_pub_ = now;

    mission_msgs::Phase msg;
    msg.header.stamp = now;
    msg.header.frame_id = "map";
    msg.phase = static_cast<uint8_t>(phase);
    switch (phase) {
      case PHASE_IDLE: msg.note = "idle"; break;
      case PHASE_TAKEOFF: msg.note = "takeoff"; break;
      case PHASE_AVOID: msg.note = "avoid"; break;
      case PHASE_GATE: msg.note = "gate_ring"; break;
      case PHASE_VISION: msg.note = "vision"; break;
      case PHASE_LAND: msg.note = "land"; break;
      case PHASE_DONE: msg.note = "done"; break;
      default: msg.note = "other"; break;
    }
    phase_pub_.publish(msg);
  }

  void logStatus(int phase, const ros::Time& now) {
    if (!last_log_.isZero() && (now - last_log_).toSec() < 1.0) return;
    last_log_ = now;
    const double tx = curTaskX();
    const double ty = curTaskY();
    const double d = grid_.ready
                         ? static_cast<double>(grid_.distAt(tx, ty)) - active_clear_
                         : -1.0;
    ROS_INFO("[phase %d] task(%.2f, %.2f) z=%.2f d_signed=%.2f v=(%.2f, %.2f)",
             phase, tx, ty, curOdomZ(), d, last_vx_, last_vy_);
  }

 private:
  // ==================== 回调 ====================
  void onGrid(const nav_msgs::OccupancyGrid::ConstPtr& msg) {
    // 只算一次距离场；安全距离 clear 在规划/控制时作为参数传入
    grid_.fromMsg(*msg);
  }

  void onGate(const geometry_msgs::Point::ConstPtr& msg) {
    if (!std::isfinite(msg->x) || !std::isfinite(msg->y)) {
      gate_valid_ = false;
      return;
    }
    double x = msg->x, y = msg->y;
    // 兼容未做 task 转换的感知节点：门区任务 y ∈ [-3,0]，map/odom y 会 > 0
    if (y > 0.5) {
      x += cp_.task_origin_x;
      y += cp_.task_origin_y;
    }
    gate_det_x_ = x;
    gate_det_y_ = y;
    gate_valid_ = true;
    gate_stamp_ = ros::Time::now();

    // 门心是静态的：雷达斜视角暂时看不到门洞时（当前帧 NaN），
    // 仍可用最近一次有效值把飞机退到过渡区、把 y 对正。
    gate_last_x_ = x;
    gate_last_y_ = y;
    gate_last_valid_ = true;
    gate_last_stamp_ = gate_stamp_;
  }

  void onRing(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    const auto& p = msg->pose.position;
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
      ring_valid_ = false;
      return;
    }
    double x = p.x, y = p.y;
    // 兼容未做 task 转换的感知节点：穿环区任务 y ∈ [-5.3,-3.7]
    if (y > -3.0) {
      x += cp_.task_origin_x;
      y += cp_.task_origin_y;
    }
    ring_det_x_ = x;
    ring_det_y_ = y;
    ring_valid_ = true;
    ring_stamp_ = ros::Time::now();
  }

  void onQrResult(const mission_msgs::QrResult::ConstPtr& msg) {
    if (!validText(msg->text)) return;
    qr_text_ = msg->text;
    qr_stamp_ = ros::Time::now();
    qr_result_valid_ = true;
  }

  void onQrTruth(const std_msgs::String::ConstPtr& msg) {
    qr_truth_ = msg->data;
    qr_truth_valid_ = !qr_truth_.empty();
  }

  void onTargetImage(const mission_msgs::TargetPose::ConstPtr& msg) {
    const auto& p = msg->pose.pose.position;
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) return;
    double x = p.x, y = p.y;
    // msg 注释写"世界系"，接口约定写"任务书坐标"。按 frame_id / 数值兼容：
    // 视觉区 task x = 15.5，world x = 5.5。
    const std::string& f = msg->pose.header.frame_id;
    if (f == "world" || f == "gazebo" || x < 10.0) {
      x -= cp_.world_offset_x;   // world -> task（world_offset_x = -10）
    }
    target_x_ = x;
    target_y_ = y;
    target_label_ = msg->label;
    target_stamp_ = ros::Time::now();
    target_valid_ = true;
  }

  void onModelStates(const gazebo_msgs::ModelStates::ConstPtr& msg) {
    models_ = *msg;
    has_models_ = true;
  }

  // ==================== 工具函数 ====================
  static bool validText(const std::string& s) {
    return s == "doubao" || s == "qianwen" || s == "pangu";
  }

  double curTaskX() const { return local_pos.pose.pose.position.x + cp_.task_origin_x; }
  double curTaskY() const { return local_pos.pose.pose.position.y + cp_.task_origin_y; }
  double curOdomZ() const { return local_pos.pose.pose.position.z; }
  // 机体速度（odom 系，与位置同系，纯平移故与 task 系一致）
  double curOdomVx() const { return local_pos.twist.twist.linear.x; }
  double curOdomVy() const { return local_pos.twist.twist.linear.y; }

  // 位置保持（task -> odom）
  void publishHoldTask(double tx, double ty, double z) {
    setpoint_.type_mask = MASK_POS;
    setpoint_.position.x = tx - cp_.task_origin_x;
    setpoint_.position.y = ty - cp_.task_origin_y;
    setpoint_.position.z = z;
    setpoint_.yaw = 0.0;
    last_vx_ = last_vy_ = 0.0;
  }

  // xy 速度 + z 位置（任务书系与 odom 系只差平移，速度同向）
  void publishVelTask(double vx, double vy, double z) {
    setpoint_.type_mask = MASK_VEL;
    setpoint_.velocity.x = vx;
    setpoint_.velocity.y = vy;
    setpoint_.position.z = z;
    setpoint_.yaw = 0.0;
    last_vx_ = vx;
    last_vy_ = vy;
  }

  // 位置 P 控制 -> 限速速度指令；到点并稳定 settle 秒后返回 true
  bool gotoTask(double tx, double ty, double z, double vmax, double tol,
                const ros::Time& now, double settle, double lat_vmax = 0.0) {
    // 世界系速度估计（位置差分 + 一阶低通）：与速度指令同系，
    // 不依赖机体系/ yaw，避免 yaw 漂移时阻尼方向反掉。
    {
      const double txw = curTaskX(), tyw = curTaskY();
      if (!last_vt_.isZero()) {
        const double dtv = (now - last_vt_).toSec();
        if (dtv > 1e-3) {
          const double k = 0.35;
          wvx_ += k * ((txw - last_tx_) / dtv - wvx_);
          wvy_ += k * ((tyw - last_ty_) / dtv - wvy_);
        }
      }
      last_tx_ = txw;
      last_ty_ = tyw;
      last_vt_ = now;
    }

    // 目标变了就重置"到点稳定"计时
    if (std::fabs(tx - nav_tx_) > 0.05 || std::fabs(ty - nav_ty_) > 0.05 ||
        std::fabs(z - nav_tz_) > 0.05) {
      nav_tx_ = tx;
      nav_ty_ = ty;
      nav_tz_ = z;
      settle_since_ = ros::Time(0);
    }

    const double ex = tx - curTaskX();
    const double ey = ty - curTaskY();
    const double dist = std::hypot(ex, ey);

    // P 增益 1.5，速度限幅
    // 默认按合矢量归一化；lat_vmax > 0 时 x/y 各自限幅。
    // 合矢量归一化会把 y 修正按 |ex| 的比例压小：穿环时 x 误差好几米，
    // 横向就被压到 0.01 m/s，等于不纠偏，而环洞两侧只剩 0.17 m 余量。
    double vx = 1.5 * ex;
    double vy = 1.5 * ey;
    if (lat_vmax > 0.0) {
      // 横向单独用更高增益：前飞时存在约 0.09 m/s 的常值侧向漂移，
      // k=1.5 会留下 6 cm 稳态误差，而环洞两侧余量只有 17 cm。
      // 位置 P + 速度阻尼：仿真里存在约 0.1 m/s 的常值横向漂移，
      // 纯 P 会留 3~5 cm 稳态误差，且起步/到点时在 ±0.3 m/s 上来回振荡，
      // 2 s 只推进 5~8 cm。加 -kd*v_meas 后既压住振荡又抵掉漂移。
      vx = std::max(-vmax, std::min(vmax, vx - lat_kd_ * wvx_));
      vy = std::max(-lat_vmax, std::min(lat_vmax, 3.0 * ey - lat_kd_ * wvy_));
    } else {
      const double vn = std::hypot(vx, vy);
      if (vn > vmax && vn > 1e-9) {
        vx *= vmax / vn;
        vy *= vmax / vn;
      }
    }

    // 加速度限幅，避免阶段切换时指令突变
    double dt = last_nav_time_.isZero()
                    ? (1.0 / 20.0)
                    : (now - last_nav_time_).toSec();
    last_nav_time_ = now;
    dt = std::min(0.2, std::max(0.01, dt));
    double dvx = vx - nav_vx_;
    double dvy = vy - nav_vy_;
    const double dv = std::hypot(dvx, dvy);
    const double dvmax = 0.8 * dt;
    if (dv > dvmax && dv > 1e-9) {
      dvx *= dvmax / dv;
      dvy *= dvmax / dv;
    }
    nav_vx_ += dvx;
    nav_vy_ += dvy;
    publishVelTask(nav_vx_, nav_vy_, z);

    const bool near = dist < tol && std::fabs(curOdomZ() - z) < 0.15;
    if (!near) {
      settle_since_ = ros::Time(0);
      return false;
    }
    if (settle_since_.isZero()) settle_since_ = now;
    return (now - settle_since_).toSec() >= settle;
  }

  // ==================== 穿环 ====================
  bool ringStep(const ros::Time& now) {
    const double tx = curTaskX();
    const double ty = curTaskY();

    // 0) 等环检测：连续 5 帧一致才锁定（单帧会被墙/柱子带偏 1 m）
    if (ring_stage_ == 0) {
      if (ring_valid_ && (now - ring_stamp_).toSec() < 0.5) {
        const double dx = ring_det_x_ - tx;
        if (dx > 0.3 && dx < 6.0 &&
            ring_det_y_ < -3.0 && ring_det_y_ > -6.0) {
          if (ring_samples_ == 0) {
            ring_ymin_ = ring_ymax_ = ring_det_y_;
            ring_sum_ = 0.0;
          }
          ring_ymin_ = std::min(ring_ymin_, static_cast<double>(ring_det_y_));
          ring_ymax_ = std::max(ring_ymax_, static_cast<double>(ring_det_y_));
          ring_sum_ += ring_det_y_;
          ++ring_samples_;
          ring_last_ = now;

          ring_hist_[ring_samples_ - 1] = ring_det_y_;
          if (ring_samples_ >= 9 && (ring_ymax_ - ring_ymin_) < 0.25) {
            std::array<double, 64> tmp = ring_hist_;
            std::sort(tmp.begin(), tmp.begin() + ring_samples_);
            ring_x_ = ring_det_x_;
            ring_y_ = tmp[ring_samples_ / 2];         // 中位数，抗偏样本
            ring_y_locked_ = ring_y_;
            ring_stage_ = 1;
            ring_samples_ = 0;
            settle_since_ = ros::Time(0);
            ROS_INFO("锁定方环：y=%.2f（%d 帧，极差 %.2f）",
                     ring_y_, 5, ring_ymax_ - ring_ymin_);
          } else if ((now - ring_last_).toSec() > 1.5 || ring_samples_ > 40) {
            ring_samples_ = 0;                        // 数据发散，重来
          }
        }
      }
      if (ring_stage_ == 0) {
        if (ring_wait_start_.isZero()) ring_wait_start_ = now;
        // 8 s 还看不到环：跳过穿环，保住后面的视觉与降落
        if ((now - ring_wait_start_).toSec() > 12.0) {
          ROS_WARN("等待方环超时（12 s），跳过穿环");
          return true;
        }
        publishHoldTask(tx, ty, altitude_);
        ROS_WARN_THROTTLE(1.0, "等待 /perception/ring_pose ...");
        if ((now - gate_enter_time_).toSec() > gate_timeout_) {
          // 感知还没给出环心：仿真期允许退到 Gazebo 的 ring 模型真值，
          // 只用于联调；实机/评测时 use_sim_truth_ 为 false。
          double rx = 0.0, ry = 0.0;
          if (use_sim_truth_ && findModelPose("ring", rx, ry)) {
            ring_x_ = rx;
            ring_y_ = ry;
            ring_y_locked_ = ry;
            ring_stage_ = 1;
            settle_since_ = ros::Time(0);
            ROS_WARN("环检测未就绪，仿真期用 Gazebo ring 真值：task(%.2f, %.2f)",
                     rx, ry);
          } else {
            ROS_ERROR_ONCE("等待方环超时（%.1f s），保持悬停", gate_timeout_);
          }
        }
        return false;
      }
    }

    // 1) 对位：退到穿环区西侧，只把 y 对正（环心的 x 检测不可信）
    if (ring_stage_ == 1) {
      // 对位容差必须小于环洞余量：环内径 1.0 m、机身（含桨）宽 0.656 m，
      // 两侧只剩 0.17 m。原来 0.25 m 就判"对位完成"，等于带着偏差开穿。
      if (gotoTask(8.3, ring_y_, altitude_, gate_vmax_, tol_align_, now, 0.5, 0.30)) {
        ring_stage_ = 2;
        ring_progress_time_ = now;
        ring_last_x_ = tx;
        settle_since_ = ros::Time(0);
        ROS_INFO("环前对位完成（y=%.2f），开始穿环", ring_y_);
      }
      return false;
    }

    // 2) 穿环：保持 y=环心，从 x=8.3 直穿到 12.3
    //    环心 x 的检测误差可达 1.5 m，若按 ring_x±0.9 走会停在环前蹭侧柱；
    //    但 y 的检测是准的，洞口中心对得上就能穿过去。
    if (ring_stage_ == 2) {
      // 前 1.5 s 是加速段，别拿来判超时；窗口 3 s、门限 0.15 m，
      // 对应 0.16 m/s 指令的 31%，比原来 2 s/0.12 m（37%）宽松，
      // 但足够抓出真被卡住（仿真里卡死时 3 s 只走 0.05 m）。
      if ((now - ring_progress_time_).toSec() > 3.0) {
        ring_progress_time_ = now;
        const double adv = tx - ring_last_x_;
        ring_last_x_ = tx;
        if (adv < 0.15) {
          ++ring_try_;
          if (ring_try_ >= 5) {
            ROS_WARN("穿环连续受阻 %d 次，跳过方环", ring_try_);
            return true;
          }
          // 偏移必须小于环洞单侧余量 0.17 m，原来 ±0.20 等于直接撞柱
          const double offs[4] = {-retry_step1_, retry_step1_,
                                  -retry_step2_, retry_step2_};
          ring_y_ = ring_y_locked_ + offs[(ring_try_ - 1) % 4];
          ROS_WARN("穿环受阻（2 s 前进 %.2f m），改试 y=%.2f（第 %d 次）",
                   adv, ring_y_, ring_try_);
          ring_stage_ = 1;                 // 退回对位，换 y 再穿
          settle_since_ = ros::Time(0);
          return false;
        }
      }
      // 一路用 0.30 m/s 的横向控制权把 y 压回环心（x 降速到 0.18）
      const bool arrived =
          gotoTask(12.3, ring_y_, altitude_, v_cross_, 0.20, now, 0.2, 0.30);
      if (arrived || tx > 11.9) {
        ROS_INFO("穿过方环：task x=%.2f（y=%.2f，尝试 %d 次）", tx, ring_y_,
                 ring_try_ + 1);
        return true;
      }
      return false;
    }
    return false;
  }

  // ==================== 穿门 ====================
  bool doorStep(const ros::Time& now) {
    const double tx = curTaskX();
    const double ty = curTaskY();

    switch (door_stage_) {
      // 0) 等门检测：只接受前方 3 m 内的那面墙，避免直接锁定 x=12 的远门
      case 0:
        if (gate_valid_ && (now - gate_stamp_).toSec() < 0.5) {
          const double dx = gate_det_x_ - tx;
          if (dx > 0.3 && dx < 3.0 &&
              gate_det_x_ > 8.5 && gate_det_x_ < 12.6 &&
              gate_det_y_ > -3.2 && gate_det_y_ < 0.2) {
            gate_x_ = gate_det_x_;
            gate_y_ = gate_det_y_;
            // 从环区(y<-3)过来时，先从 x<8 的过渡区拐到门的 y，
            // 否则直线会撞上 y=-3、x 8~12 的隔墙
            door_stage_ = (tx < 7.9 && gate_y_ > -3.2) ? 1 : 2;
            settle_since_ = ros::Time(0);
            ROS_INFO("锁定门：task x=%.2f y=%.2f", gate_x_, gate_y_);
          }
        }
        if (door_stage_ == 0) {
          // 门还不在 3 m 内时不能原地悬停：飞机停在偏门心的位置，
          // 近处那道墙的门洞会进入雷达的斜视角盲区，gate_center 反而变 NaN。
          // 只要已知门 y，就先退到 x=7.6 的过渡区把 y 对正，
          // 让近墙门洞正对雷达，再由下一帧检测锁定。
          const bool have_fresh =
              gate_valid_ && (now - gate_stamp_).toSec() < 0.5;
          const bool have_last =
              gate_last_valid_ && (now - gate_last_stamp_).toSec() < 10.0;
          if (have_fresh && gate_det_y_ > -3.2 && gate_det_y_ < 0.2) {
            gotoTask(7.2, gate_det_y_, altitude_, 0.5, 0.2, now, 0.2);
          } else if (have_last && gate_last_y_ > -3.2 && gate_last_y_ < 0.2) {
            // 当前帧看不到门洞，但门心是静态的，用最近一次有效值先把 y 对正
            gotoTask(7.2, gate_last_y_, altitude_, 0.5, 0.2, now, 0.2);
          } else {
            publishHoldTask(tx, ty, altitude_);
          }
          ROS_WARN_THROTTLE(1.0, "等待 /perception/gate_center ...");
          if ((now - gate_enter_time_).toSec() > gate_timeout_) {
            ROS_ERROR_ONCE("等待门超时（%.1f s），保持悬停", gate_timeout_);
          }
          return false;
        }
        break;

      // 1) 过渡区里先把 y 对到门洞
      case 1:
        // 过渡区退到 x=7.2：门区墙从 x=8 起，原 7.6 只剩 7 cm 横距
        if (gotoTask(7.2, gate_y_, altitude_, 0.6, 0.12, now, 0.3)) {
          door_stage_ = 2;
          settle_since_ = ros::Time(0);
        }
        break;

      // 2) 门前 0.8 m 对位
      case 2:
        // 门洞也只有 1.0 m 宽：对位容差收到 0.10，并给横向独立控制权
        if (gotoTask(gate_x_ - 0.8, gate_y_, altitude_, gate_vmax_, tol_align_, now, 0.5, 0.30)) {
          door_stage_ = 3;
          door_progress_time_ = now;
          door_last_tx_ = tx;
          settle_since_ = ros::Time(0);
          ROS_INFO("门前对位完成，开始穿门");
        }
        break;

      // 3) 穿门（带受阻检测：2 s 没前进就退回重新对位，连续 3 次放弃这道门）
      case 3: {
        if ((now - door_progress_time_).toSec() > 2.0) {
          door_progress_time_ = now;
          const double advanced = tx - door_last_tx_;
          door_last_tx_ = tx;
          if (advanced < 0.10) {
            ++door_retry_;
            if (door_retry_ >= 3) {
              ROS_WARN("穿门连续受阻，跳过这道门（改走跳关通道）");
              return true;
            }
            ROS_WARN("穿门受阻（2 s 仅前进 %.2f m），第 %d 次重试", advanced, door_retry_);
            door_stage_ = 1;
            settle_since_ = ros::Time(0);
            break;
          }
        }
        if (gotoTask(gate_x_ + 0.8, gate_y_, altitude_, v_cross_, 0.20,
                     now, 0.2, 0.30) ||
            tx > gate_x_ + 0.5) {
          ROS_INFO("穿过门 x=%.2f：task x=%.2f", gate_x_, tx);
          if (tx > 12.2) return true;
          // 门区有两道墙，穿完第一道继续找下一道
          door_stage_ = 0;
          gate_valid_ = false;
          settle_since_ = ros::Time(0);
        }
        break;
      }
    }
    return false;
  }

  // ==================== 视觉目标 ====================
  void resolveTargetImage() {
    // 视觉节点给的 /target_image 优先
    if (target_valid_ && (ros::Time::now() - target_stamp_).toSec() < 30.0 &&
        target_label_.find(qr_answer_) != std::string::npos) {
      target_resolved_ = true;
      ROS_INFO("使用 /target_image：%s task(%.2f, %.2f)", target_label_.c_str(),
               target_x_, target_y_);
      return;
    }
    // 队友代码未到：仿真期用 Gazebo 里的 pad_<name> 真值
    if (use_sim_truth_) {
      double tx = 0.0, ty = 0.0;
      if (findPadPose(qr_answer_, tx, ty)) {
        target_x_ = tx;
        target_y_ = ty;
        target_resolved_ = true;
        ROS_WARN_ONCE("视觉节点未发 /target_image，仿真期用 pad_%s 真值 task(%.2f, %.2f)",
                      qr_answer_.c_str(), tx, ty);
      }
    }
  }

  bool findModelPose(const std::string& model, double& tx, double& ty) const {
    if (!has_models_) return false;
    for (size_t i = 0; i < models_.name.size(); ++i) {
      if (models_.name[i] == model) {
        tx = models_.pose[i].position.x - cp_.world_offset_x;  // world -> task
        ty = models_.pose[i].position.y;
        return true;
      }
    }
    return false;
  }

  bool findPadPose(const std::string& name, double& tx, double& ty) const {
    return findModelPose("pad_" + name, tx, ty);
  }

  // ==================== 避障规划 ====================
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
    // 兜底层级必须保底：grid_inflation(0.34) + clear 仍要 > 机身半径 0.33，
    // 否则降级后的路径会贴着柱面走，实飞必然蹭。
    const double floor_clear = 0.03;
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

      if (k > 0) ROS_WARN("A* 降级：clear=%.2f（第 %d 级）", clear, k + 1);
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
        for (int k2 = 0; k2 <= 10; ++k2) {
          const double t = k2 / 10.0;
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

  // ==================== 成员 ====================
  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Subscriber grid_sub_, gate_sub_, ring_sub_, qr_sub_, qr_truth_sub_;
  ros::Subscriber target_sub_, model_sub_;
  ros::Publisher phase_pub_;
  ros::ServiceClient set_mode_client_;

  mavros_msgs::PositionTarget setpoint_;

  mission::GridMap grid_;
  mission::PathFollower follower_;
  mission::ControllerParams ctrl_;
  CoordParams cp_;
  mission::Pt goal_task_{7.5, -4.0};

  double altitude_ = 1.2;
  double extra_inflation_ = 0.15;
  double clear_gain_ = 0.30;
  double active_clear_ = 0.15;   // 当前路径实际使用的安全距离
  int replan_cnt_ = 0;           // 重规划迟滞计数
  double dt_ = 1.0 / 20.0;       // 实际循环间隔（由 setpoint 发布周期决定）
  std::vector<mission::Pt> path_;
  bool planned_ = false;

  // 起飞
  ros::Time takeoff_stable_;
  ros::Time takeoff_done_;

  // 穿门 / 穿环
  std::string gate_mode_ = "ring";
  bool gate_started_ = false;
  std::string gate_phase_ = "door";
  int bypass_stage_ = 0;
  ros::Time bypass_start_;
  bool do_both_ = true;
  int gate_stage_ = 0;          // 0 等待 / 1 对位 / 2 穿越 / 3 完成
  ros::Time gate_enter_time_;
  double gate_timeout_ = 5.0;
  double gate_vmax_ = 0.35;
  double lat_kd_ = 0.7;          // 世界系速度阻尼系数
  double retry_step1_ = 0.06;    // 受阻重试第一次横向偏移 [m]
  double retry_step2_ = 0.12;    // 第二次
  double v_cross_ = 0.16;        // 穿越速度 [m/s]
  double tol_align_ = 0.10;      // 对位容差 [m]
  double wvx_ = 0.0, wvy_ = 0.0; // 世界系速度估计（差分+低通）
  double last_tx_ = 0.0, last_ty_ = 0.0;
  ros::Time last_vt_;
  ros::Time ring_wait_start_;
  bool gate_valid_ = false;
  double gate_det_x_ = 0.0, gate_det_y_ = 0.0;
  ros::Time gate_stamp_;
  double gate_x_ = 0.0, gate_y_ = 0.0;
  bool gate_last_valid_ = false;
  double gate_last_x_ = 0.0, gate_last_y_ = 0.0;
  ros::Time gate_last_stamp_;
  bool ring_valid_ = false;
  double ring_det_x_ = 0.0, ring_det_y_ = 0.0;
  ros::Time ring_stamp_;
  int ring_try_ = 0;                 // 穿环受阻重试次数
  ros::Time ring_progress_time_;     // 上次检查穿环进度的时刻
  double ring_last_x_ = 0.0;         // 上次检查时的 task x
  int ring_samples_ = 0;
  std::array<double, 64> ring_hist_{};
  double ring_sum_ = 0.0, ring_ymin_ = 0.0, ring_ymax_ = 0.0;
  ros::Time ring_last_;
  int ring_stage_ = 0;          // 0 等待 / 1 对位 / 2 穿越
  double ring_x_ = 0.0, ring_y_ = 0.0;
  double ring_y_locked_ = 0.0;   // 锁定时记录的环心 y，重试偏移以它为基准
  int door_retry_ = 0;              // 穿门重试次数
  ros::Time door_progress_time_;    // 上次检查进度的时刻
  double door_last_tx_ = 0.0;       // 上次检查时的 task x
  int door_stage_ = 0;          // 0 等待 / 1 过渡区 / 2 对位 / 3 穿越

  // 视觉
  bool use_sim_truth_ = false;
  double qr_x_ = 13.5, qr_y_ = -4.0;
  int scan_idx_ = 0;          // 图区扫描序号（y=-2/-4/-6）
  double search_x_ = 15.5;   // 图区搜索点（任务书坐标）
  double search_y_ = -4.0;
  double image_x_ = 15.5;
  double vision_wait_ = 3.0;
  bool vision_started_ = false;
  int vision_stage_ = 0;        // 0 去二维码 / 1 等识别 / 2 去图片
  ros::Time vision_stage_time_, vision_arrive_;
  bool qr_result_valid_ = false;
  std::string qr_text_;
  ros::Time qr_stamp_;
  bool qr_truth_valid_ = false;
  std::string qr_truth_;
  std::string qr_answer_;
  bool target_valid_ = false;
  double target_x_ = 0.0, target_y_ = 0.0;
  std::string target_label_;
  ros::Time target_stamp_;
  bool target_resolved_ = false;
  ros::Time last_target_try_;
  bool has_models_ = false;
  gazebo_msgs::ModelStates models_;

  // 降落
  bool land_started_ = false;
  double land_x_ = 0.0, land_y_ = 0.0;
  ros::Time land_request_time_, land_low_time_, land_enter_time_;
  bool done_logged_ = false;

  // gotoTask 的内部状态
  double nav_tx_ = 1e9, nav_ty_ = 1e9, nav_tz_ = 1e9;
  double nav_vx_ = 0.0, nav_vy_ = 0.0;
  ros::Time settle_since_, last_nav_time_;

  // 日志
  double last_vx_ = 0.0, last_vy_ = 0.0;
  double min_boundary_ = 1e9;
  double min_surface_ = 1e9;
  double grid_inflation_ = 0.34;
  double half_cell_ = 0.05;
  ros::Time last_phase_pub_, last_log_, last_plan_, stuck_since_;
};

// ==================== main ====================
int main(int argc, char** argv) {
  // 防止中文输出乱码
  setlocale(LC_ALL, "");

  // 初始化ROS节点
  ros::init(argc, argv, "mission_node");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  // 订阅mavros相关话题
  ros::Subscriber state_sub =
      nh.subscribe<mavros_msgs::State>("mavros/state", 10, state_cb);
  ros::Subscriber local_pos_sub = nh.subscribe<nav_msgs::Odometry>(
      "/mavros/local_position/odom", 10, local_pos_cb);

  // 发布无人机多维控制话题
  ros::Publisher mavros_setpoint_pos_pub =
      nh.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 100);

  // 创建服务客户端
  ros::ServiceClient arming_client =
      nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
  ros::ServiceClient set_mode_client =
      nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");

  // 设置话题发布频率，需要大于2Hz，飞控连接有500ms的心跳包
  ros::Rate rate(20);

  // 参数读取
  nh.param<float>("if_debug", if_debug, 1.0f);
  nh.param<float>("err_max", err_max, 0.2f);
  nh.param<float>("avoidance/altitude", ALTITUDE, 1.2f);
  print_param();

  // 任务对象：算法、感知订阅、阶段状态都收在这里
  Mission mission(nh, pnh);

  // 等待连接到飞控
  while (ros::ok() && !current_state.connected) {
    ros::spinOnce();
    rate.sleep();
  }

  // 定义客户端变量，设置为offboard模式
  mavros_msgs::SetMode offb_set_mode;
  offb_set_mode.request.custom_mode = "OFFBOARD";

  // 定义客户端变量，请求无人机解锁
  mavros_msgs::CommandBool arm_cmd;
  arm_cmd.request.value = true;

  // 记录当前时间，并赋值给变量last_request
  ros::Time last_request = ros::Time::now();

  // 起飞段：原地升到 ALTITUDE，稳定悬停 3 秒后再进任务
  mission_num = PHASE_TAKEOFF;
  while (ros::ok()) {
    if (current_state.mode != "OFFBOARD" &&
        (ros::Time::now() - last_request > ros::Duration(3.0))) {
      if (if_debug == 1) {
        if (set_mode_client.call(offb_set_mode) &&
            offb_set_mode.response.mode_sent) {
          ROS_INFO("Offboard enabled");
        }
      } else {
        ROS_INFO("Waiting for OFFBOARD mode");
      }
      last_request = ros::Time::now();
    } else {
      if (!current_state.armed &&
          (ros::Time::now() - last_request > ros::Duration(3.0))) {
        if (arming_client.call(arm_cmd) && arm_cmd.response.success) {
          ROS_INFO("Vehicle armed");
        }
        last_request = ros::Time::now();
      }
    }

    if (mission.takeoffStep(ros::Time::now())) {
      mission_num = PHASE_AVOID;
      last_request = ros::Time::now();
      break;
    }

    mavros_setpoint_pos_pub.publish(mission.setpoint());
    mission.publishPhase(mission_num);
    ros::spinOnce();
    rate.sleep();
  }

  // 主任务循环：switch 推进 mission_num
  while (ros::ok()) {
    const ros::Time now = ros::Time::now();

    switch (mission_num) {
      // 避障：x 1 -> 7
      case PHASE_AVOID:
        if (mission.avoidStep(now)) {
          mission_num = PHASE_GATE;
          last_request = now;
        }
        break;

      // 穿门或穿环：x 8 -> 12
      case PHASE_GATE:
        if (mission.gateStep(now)) {
          mission_num = PHASE_VISION;
          last_request = now;
        }
        break;

      // 视觉识别：二维码 + 图片，x 13 -> 17
      case PHASE_VISION:
        if (mission.visionStep(now)) {
          mission_num = PHASE_LAND;
          last_request = now;
        }
        break;

      // 降落
      case PHASE_LAND:
        if (mission.landStep(now)) {
          mission_num = PHASE_DONE;
          last_request = now;
        }
        break;

      // 结束
      case PHASE_DONE:
      default:
        mission.doneStep(now);
        break;
    }

    mavros_setpoint_pos_pub.publish(mission.setpoint());
    mission.publishPhase(mission_num);
    mission.logStatus(mission_num, now);
    ros::spinOnce();
    rate.sleep();
  }
  return 0;
}
