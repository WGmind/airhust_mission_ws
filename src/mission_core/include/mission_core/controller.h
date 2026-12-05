#pragma once
// 局部层：沿 A* 路径做纯跟踪 + 近距离斥力兜底 + 按净距限速 + 加速度限幅。
// 关键点：
//   - 前瞻点必须"看得见"（视线不被障碍挡住），否则会从拐点内侧切过去；
//   - 净距 dmin 是"到安全边界"的距离 = 距离场 - clear，clear 由规划层给出。
// 坐标系：任务书坐标；速度指令与 odom 系同向，可直接发给飞控。
#include "mission_core/astar.h"
#include "mission_core/grid_map.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace mission {

struct ControllerParams {
  double R_out = 0.25;      // 安全斥力外圈 [m]（只做碰撞兜底）
  double R_in = 0.12;       // 安全斥力内圈 [m]
  double p_R = 1.0;
  double p_r = 2.0;
  double k_att = 1.5;       // 朝前瞻点的比例增益
  double k_tangent = 0.45;   // 切向力
  double v_max = 0.80;      // 空旷段限速 [m/s]
  double v_min = 0.30;      // 基础速度 / 脱困速度
  double k_clear = 1.2;     // v_cap = v_min + k_clear * 最近障碍距离
  double a_max = 0.80;      // 速度指令变化率限幅 [m/s²]
  double lookahead = 0.80;  // 前瞻距离 [m]
  double goal_tol = 0.25;   // 到达判定 [m]
};

class PathFollower {
 public:
  void reset() {
    path_.clear();
    last_vx_ = last_vy_ = 0.0;
  }

  void setPath(const std::vector<Pt>& p) {
    path_ = p;  // 保留上一周期的速度，重规划时不会突变成 0
  }

  bool empty() const { return path_.empty(); }

  // 返回 true 表示已到路径末端；任务层的到达判定应使用固定目标点，而不是这个返回值。
  bool step(const GridMap& g, const Pt& pos, double dt, const ControllerParams& P,
            double clear, double& vx, double& vy) {
    vx = vy = 0.0;
    if (path_.empty()) return false;

    const double dmin = std::max(0.0, static_cast<double>(g.distAt(pos.x, pos.y)) - clear);
    const int nidx = g.nearestAt(pos.x, pos.y);

    double vx0 = 0.0, vy0 = 0.0;

    if (dmin < 0.06 && nidx >= 0) {
      // 已经陷进安全边界：先沿"背离最近障碍"的方向退出来，不再追路径
      const double nx = g.cx(nidx % g.w);
      const double ny = g.cy(nidx / g.w);
      double ex = pos.x - nx, ey = pos.y - ny;
      double en = std::hypot(ex, ey);
      if (en < 1e-6) { ex = -1.0; ey = 0.0; en = 1.0; }
      vx0 = P.v_min * ex / en;
      vy0 = P.v_min * ey / en;
    } else {
      // 引力：朝"可见的前瞻点"
      const Pt target = lookaheadPoint(g, pos, P.lookahead, clear);
      double ax = P.k_att * (target.x - pos.x);
      double ay = P.k_att * (target.y - pos.y);
      const double am = std::hypot(ax, ay);
      if (am > P.v_max && am > 1e-9) {
        ax *= P.v_max / am;
        ay *= P.v_max / am;
      }

      // 近距离斥力兜底：只在快撞时介入
      double rx = 0.0, ry = 0.0;
      if (dmin < P.R_out && nidx >= 0) {
        const double nx = g.cx(nidx % g.w);
        const double ny = g.cy(nidx / g.w);
        
        // 障碍 -> 飞机 的单位向量
        double ex = pos.x - nx, ey = pos.y - ny;
        double en = std::hypot(ex, ey);
        if (en < 1e-6) { ex = 1.0; ey = 0.0; en = 1.0; }
        ex /= en;
        ey /= en;
        
        // 径向斥力
        const double F = (dmin > P.R_in)
                             ? P.p_R * (P.R_out - dmin)
                             : P.p_R * (P.R_out - P.R_in) + P.p_r * (P.R_in - dmin);
        rx = F * ex;
        ry = F * ey;
        
        // 切向力
        const double tx0 = -ey;
        const double ty0 =  ex;
        const double pdx = target.x - pos.x;
        const double pdy = target.y - pos.y;
        const double sign = (tx0 * pdx + ty0 * pdy >= 0.0) ? 1.0 : -1.0;
        const double ft = P.k_tangent * F * sign;

        rx += ft * tx0;
        ry += ft * ty0;
      }

      vx0 = ax + rx;
      vy0 = ay + ry;
    }

    // 按净距限速：贴得越近飞得越慢，但保留一个基础速度
    const double vcap = std::min(P.v_max, P.v_min + P.k_clear * dmin);
    const double vm = std::hypot(vx0, vy0);
    if (vm > vcap && vm > 1e-9) {
      vx0 *= vcap / vm;
      vy0 *= vcap / vm;
    }

    // 加速度限幅，避免指令突变
    double dvx = vx0 - last_vx_;
    double dvy = vy0 - last_vy_;
    const double dv = std::hypot(dvx, dvy);
    const double dvmax = P.a_max * dt;
    if (dv > dvmax && dv > 1e-9) {
      dvx *= dvmax / dv;
      dvy *= dvmax / dv;
    }
    last_vx_ += dvx;
    last_vy_ += dvy;
    vx = last_vx_;
    vy = last_vy_;

    return std::hypot(path_.back().x - pos.x, path_.back().y - pos.y) < P.goal_tol;
  }

 private:
  // 把飞机投影到折线上，再从投影点沿路径【向前】量 la；
  // 同时做视线检查，避免从拐点内侧切过去。
  Pt lookaheadPoint(const GridMap& g, const Pt& pos, double la, double clear) const {
    if (path_.empty()) return pos;
    if (path_.size() == 1) return path_[0];

    size_t seg = 0;
    double tbest = 0.0, dbest = 1e18;
    for (size_t i = 0; i + 1 < path_.size(); ++i) {
      const double ax = path_[i].x, ay = path_[i].y;
      const double dx = path_[i + 1].x - ax, dy = path_[i + 1].y - ay;
      const double L2 = dx * dx + dy * dy;
      double t = (L2 > 1e-12) ? ((pos.x - ax) * dx + (pos.y - ay) * dy) / L2 : 0.0;
      t = std::max(0.0, std::min(1.0, t));
      const double cx = ax + t * dx, cy = ay + t * dy;
      const double d = std::hypot(pos.x - cx, pos.y - cy);
      if (d < dbest) { dbest = d; seg = i; tbest = t; }
    }

    Pt cur{path_[seg].x + tbest * (path_[seg + 1].x - path_[seg].x),
           path_[seg].y + tbest * (path_[seg + 1].y - path_[seg].y)};
    // 退路至少给"下一个航点"，不能给投影点本身：
    // 飞机在拐角处稍微偏离路径时，到下一个航点的视线会被膨胀格挡住，
    // 若退回 cur（≈飞机当前位置），引力为 0，飞机会永久悬停。
    // 航点本身在 A* 路径上、是安全的，朝它走让视线逐渐打开；
    // 距离过近时由斥力和限速兜底。
    Pt last_visible = (seg + 1 < path_.size()) ? path_[seg + 1] : cur;

    double acc = 0.0;
    for (size_t i = seg + 1; i < path_.size(); ++i) {
      const double seglen = std::hypot(path_[i].x - cur.x, path_[i].y - cur.y);
      if (seglen > 1e-9 && acc + seglen >= la) {
        const double need = (la - acc) / seglen;
        const Pt cand{cur.x + need * (path_[i].x - cur.x),
                      cur.y + need * (path_[i].y - cur.y)};
        return lineFree(g, pos, cand, clear) ? cand : last_visible;
      }
      acc += seglen;
      cur = path_[i];
      if (!lineFree(g, pos, cur, clear)) return last_visible;
      last_visible = cur;
    }
    return path_.back();
  }

  std::vector<Pt> path_;
  double last_vx_ = 0.0, last_vy_ = 0.0;
};

}  // namespace mission
