#pragma once
// 2D 栅格地图（任务书坐标）。
// 设计：只维护一套"到最近占用格的距离场"，安全距离 clear 作为查询参数，
// 不再反复 dilate 栅格。A* / 视线检查 / 控制器都通过 blocked(..., clear) 判断。
#include <nav_msgs/OccupancyGrid.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace mission {

static constexpr float kInf = 1e9f;

struct GridMap {
  int w = 0, h = 0;
  double res = 0.1, ox = 0.0, oy = -8.0;
  std::vector<uint8_t> occ;   // 感知给的占用（已含感知侧膨胀）
  std::vector<float> dist;    // 到最近占用格的近似距离（单位：格）
  std::vector<int> nearest;   // 最近占用格索引
  bool ready = false;

  void fromMsg(const nav_msgs::OccupancyGrid& m) {
    w = static_cast<int>(m.info.width);
    h = static_cast<int>(m.info.height);
    res = m.info.resolution;
    ox = m.info.origin.position.x;
    oy = m.info.origin.position.y;
    if (w <= 0 || h <= 0 || res <= 0) { ready = false; return; }
    occ.assign(static_cast<size_t>(w) * h, 0);
    const size_t n = std::min(m.data.size(), occ.size());
    for (size_t k = 0; k < n; ++k) occ[k] = (m.data[k] > 50) ? 1 : 0;
    computeDistance();
    ready = true;
  }

  inline int idx(int i, int j) const { return j * w + i; }
  inline bool inside(int i, int j) const { return i >= 0 && i < w && j >= 0 && j < h; }
  inline double cx(int i) const { return ox + (i + 0.5) * res; }
  inline double cy(int j) const { return oy + (j + 0.5) * res; }

  // 在感知膨胀之上再加 clear 米：距离 <= clear 的格视为不可通行
  inline bool blockedCell(int i, int j, double clear) const {
    if (!inside(i, j)) return true;
    return dist[idx(i, j)] * res <= clear + 1e-6;
  }

  bool toCell(double x, double y, int& i, int& j) const {
    i = static_cast<int>(std::floor((x - ox) / res));
    j = static_cast<int>(std::floor((y - oy) / res));
    return inside(i, j);
  }

  bool blockedAt(double x, double y, double clear) const {
    int i, j;
    if (!toCell(x, y, i, j)) return true;
    return dist[idx(i, j)] * res <= clear + 1e-6;
  }

  // 到最近占用格的距离 [m]，双线性插值，避免限速在格边界跳变
  float distAt(double x, double y) const {
    if (!ready) return 0.0f;
    const double fx = (x - ox) / res - 0.5;
    const double fy = (y - oy) / res - 0.5;
    const int i0 = static_cast<int>(std::floor(fx));
    const int j0 = static_cast<int>(std::floor(fy));
    const double tx = fx - i0, ty = fy - j0;
    const auto at = [&](int i, int j) -> float {
      if (!inside(i, j)) return 0.0f;  // 场外按贴障碍处理
      return dist[idx(i, j)];
    };
    const float a = at(i0, j0), b = at(i0 + 1, j0);
    const float c = at(i0, j0 + 1), d = at(i0 + 1, j0 + 1);
    const float top = a + (b - a) * static_cast<float>(tx);
    const float bot = c + (d - c) * static_cast<float>(tx);
    return (top + (bot - top) * static_cast<float>(ty)) * static_cast<float>(res);
  }

  int nearestAt(double x, double y) const {
    int i, j;
    if (!toCell(x, y, i, j)) return -1;
    return nearest[idx(i, j)];
  }

 private:
  void computeDistance() {
    const int N = w * h;
    dist.assign(N, kInf);
    nearest.assign(N, -1);
    for (int k = 0; k < N; ++k) {
      if (occ[k]) { dist[k] = 0.0f; nearest[k] = k; }
    }
    auto relax = [&](int i, int j, int di, int dj, float wgt) {
      const int a = idx(i + di, j + dj);
      const int b = idx(i, j);
      const float cand = dist[a] + wgt;
      if (cand < dist[b]) {
        dist[b] = cand;
        nearest[b] = nearest[a];
      }
    };
    const float d1 = 1.0f, d2 = 1.41421356f;

    for (int j = 0; j < h; ++j) {
      for (int i = 0; i < w; ++i) {
        if (dist[idx(i, j)] == 0.0f) continue;
        if (i > 0) relax(i, j, -1, 0, d1);
        if (j > 0) relax(i, j, 0, -1, d1);
        if (i > 0 && j > 0) relax(i, j, -1, -1, d2);
        if (i + 1 < w && j > 0) relax(i, j, 1, -1, d2);
      }
    }
    for (int j = h - 1; j >= 0; --j) {
      for (int i = w - 1; i >= 0; --i) {
        if (dist[idx(i, j)] == 0.0f) continue;
        if (i + 1 < w) relax(i, j, 1, 0, d1);
        if (j + 1 < h) relax(i, j, 0, 1, d1);
        if (i + 1 < w && j + 1 < h) relax(i, j, 1, 1, d2);
        if (i > 0 && j + 1 < h) relax(i, j, -1, 1, d2);
      }
    }
  }
};

}  // namespace mission
