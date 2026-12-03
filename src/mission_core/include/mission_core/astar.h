#pragma once
// A*（8 邻域 + octile 启发式）+ 视线简化。
// 不可通行判定统一走 blockedCell(..., clear)，clear 是"感知膨胀之上再加的安全距离"。
#include "mission_core/grid_map.h"

#include <algorithm>
#include <cmath>
#include <queue>
#include <utility>
#include <vector>

namespace mission {

struct Pt {
  double x = 0.0;
  double y = 0.0;
};

inline double octile(int dx, int dy) {
  const int a = std::abs(dx), b = std::abs(dy);
  return (a > b) ? (a - b) + 1.41421356 * b : (b - a) + 1.41421356 * a;
}

// 起点/终点落在不可通行区时就近找一个空格
inline bool nearestFree(const GridMap& g, int& i, int& j, double clear) {
  if (!g.blockedCell(i, j, clear)) return true;
  for (int r = 1; r <= 40; ++r) {
    for (int dj = -r; dj <= r; ++dj) {
      for (int di = -r; di <= r; ++di) {
        if (std::max(std::abs(di), std::abs(dj)) != r) continue;
        const int a = i + di, b = j + dj;
        if (g.inside(a, b) && !g.blockedCell(a, b, clear)) { i = a; j = b; return true; }
      }
    }
  }
  return false;
}

inline std::vector<Pt> planAStar(const GridMap& g, Pt start, Pt goal, double clear,
                                 float clear_gain = 0.0f) {
  std::vector<Pt> out;
  if (!g.ready) return out;
  int si, sj, gi, gj;
  if (!g.toCell(start.x, start.y, si, sj)) return out;
  if (!g.toCell(goal.x, goal.y, gi, gj)) return out;
  if (!nearestFree(g, si, sj, clear) || !nearestFree(g, gi, gj, clear)) return out;

  const int N = g.w * g.h;
  std::vector<float> gs(N, kInf);
  std::vector<int> parent(N, -1);
  std::vector<char> closed(N, 0);

  using QE = std::pair<float, int>;
  std::priority_queue<QE, std::vector<QE>, std::greater<QE>> open;

  const int s = g.idx(si, sj);
  const int t = g.idx(gi, gj);
  gs[s] = 0.0f;
  open.push(QE(static_cast<float>(octile(gi - si, gj - sj)), s));

  static const int DX[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  static const int DY[8] = {0, 0, 1, -1, 1, -1, 1, -1};

  int iter = 0;
  while (!open.empty() && iter++ < 400000) {
    const QE top = open.top();
    open.pop();
    const int u = top.second;
    if (closed[u]) continue;
    closed[u] = 1;
    if (u == t) break;

    const int ui = u % g.w, uj = u / g.w;
    for (int k = 0; k < 8; ++k) {
      const int vi = ui + DX[k], vj = uj + DY[k];
      if (!g.inside(vi, vj) || g.blockedCell(vi, vj, clear)) continue;
      // 禁止从两个障碍的夹角里斜穿过去
      if (DX[k] != 0 && DY[k] != 0 &&
          (g.blockedCell(ui + DX[k], uj, clear) ||
           g.blockedCell(ui, uj + DY[k], clear))) {
        continue;
      }
      const int v = g.idx(vi, vj);
      const float base = (DX[k] != 0 && DY[k] != 0) ? 1.41421356f : 1.0f;
      float step = base;
      if (clear_gain > 0.0f) {
        // 离安全边界越近，代价越高：让路径走缺口中间
        const float d_m = g.dist[v] * static_cast<float>(g.res) - static_cast<float>(clear);
        step *= 1.0f + clear_gain / std::max(d_m, 0.05f);
      }
      const float ng = gs[u] + step;
      if (ng + 1e-6f < gs[v]) {
        gs[v] = ng;
        parent[v] = u;
        open.push(QE(ng + static_cast<float>(octile(gi - vi, gj - vj)), v));
      }
    }
  }

  if (t != s && parent[t] < 0) return out;

  std::vector<int> rev;
  for (int c = t; c != -1; c = parent[c]) {
    rev.push_back(c);
    if (c == s) break;
  }
  std::reverse(rev.begin(), rev.end());
  out.reserve(rev.size());
  for (int c : rev) out.push_back(Pt{g.cx(c % g.w), g.cy(c / g.w)});
  return out;
}

inline bool lineFree(const GridMap& g, Pt a, Pt b, double clear) {
  const double d = std::hypot(b.x - a.x, b.y - a.y);
  const int n = std::max(1, static_cast<int>(std::ceil(d / (g.res * 0.5))));
  for (int k = 0; k <= n; ++k) {
    const double t = static_cast<double>(k) / n;
    if (g.blockedAt(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, clear)) return false;
  }
  return true;
}

// 把折线拉直：能直连的中间点全部丢掉
inline std::vector<Pt> smoothPath(const GridMap& g, const std::vector<Pt>& path, double clear) {
  std::vector<Pt> out;
  if (path.empty()) return out;
  out.push_back(path.front());
  size_t i = 0;
  while (i + 1 < path.size()) {
    size_t j = path.size() - 1;
    for (; j > i + 1; --j) {
      if (lineFree(g, path[i], path[j], clear)) break;
    }
    out.push_back(path[j]);
    i = j;
  }
  return out;
}

}  // namespace mission
