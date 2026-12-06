// /cloud_registered (world) -> /obstacle_grid (任务书坐标)
//
// 关键：单帧点云只有几百点，细柱子经常打不到 -> 必须【累积】建图。
// 累积 + 距离场 + 按膨胀量出图，保证柱子稳定、栅格平滑。
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/OccupancyGrid.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <cmath>
#include <vector>

struct Params
{
  double world_offset_x = -10.0;
  double res = 0.1;
  double x_min = 0.0, x_max = 17.0;
  double y_min = -8.0, y_max = 0.0;
  double z_min = 0.3, z_max = 1.6;
  double inflation = 0.34;   // 机身半径：盒 0.47x0.47 半对角 0.332 / 桨盘 0.328
  double keep_seconds = 60.0;   // 累积保留时间
  int min_hits = 3;             // 同一格至少被命中几次才算占用（滤噪点）
};

static Params P;
static ros::Publisher pub;
static int W = 0, H = 0;

// 累积的原始占用（未经膨胀）
static std::vector<uint8_t> acc;     // 最终占用（命中数达到阈值）
static std::vector<uint16_t> hits;   // 每格命中次数
static std::vector<float>   last_seen;   // 每个格最后被点中的时刻 [s]
static float last_seen_cleared_ = -1e9f; // 上次做过期清理的时刻
static bool ready = false;

void ensureSize()
{
  if (W > 0 && H > 0 && static_cast<int>(acc.size()) == W * H) return;
  W = static_cast<int>(std::ceil((P.x_max - P.x_min) / P.res));
  H = static_cast<int>(std::ceil((P.y_max - P.y_min) / P.res));
  acc.assign(static_cast<size_t>(W) * H, 0);
  hits.assign(static_cast<size_t>(W) * H, 0);
  last_seen.assign(static_cast<size_t>(W) * H, -1e9f);
}

void cloudCb(const sensor_msgs::PointCloud2::ConstPtr& msg)
{
  ensureSize();
  pcl::PointCloud<pcl::PointXYZ> cloud;
  pcl::fromROSMsg(*msg, cloud);

  const float now_s = static_cast<float>(msg->header.stamp.toSec());
  int added = 0;
  for (const auto& p : cloud.points)
  {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
    if (p.z < P.z_min || p.z > P.z_max) continue;

    const double tx = p.x - P.world_offset_x;   // world -> task
    const double ty = p.y;
    const int i = static_cast<int>(std::floor((tx - P.x_min) / P.res));
    const int j = static_cast<int>(std::floor((ty - P.y_min) / P.res));
    if (i < 0 || i >= W || j < 0 || j >= H) continue;

    const size_t k = static_cast<size_t>(j) * W + i;
    if (hits[k] < 60000) ++hits[k];
    if (!acc[k] && hits[k] >= static_cast<uint16_t>(P.min_hits))
    {
      acc[k] = 1;
      ++added;
    }
    // 已占用的格持续刷新时间戳（防止被过期清理）
    if (acc[k]) last_seen[k] = now_s;
  }

  // 过期衰减（防止早期错帧永久残留）
  if (P.keep_seconds > 0.0 && now_s - last_seen_cleared_ > 5.0)
  {
    for (size_t k = 0; k < acc.size(); ++k)
      if (acc[k] && now_s - last_seen[k] > P.keep_seconds) { acc[k] = 0; hits[k] = 0; }
    last_seen_cleared_ = now_s;
  }

  if (added == 0 && ready) { /* 仍然发布，保持频率 */ }

  // 距离场（两遍 chamfer，单位：格）
  const float INF = 1e9f;
  std::vector<float> dist(acc.size(), INF);
  for (size_t k = 0; k < acc.size(); ++k)
    if (acc[k]) dist[k] = 0.0f;

  auto relax = [&](int i, int j, int di, int dj, float w) {
    const int a = (j + dj) * W + (i + di);
    const int b = j * W + i;
    const float cand = dist[a] + w;
    if (cand < dist[b]) dist[b] = cand;
  };
  const float d1 = 1.0f, d2 = 1.41421356f;
  for (int j = 0; j < H; ++j)
    for (int i = 0; i < W; ++i)
    {
      if (dist[j * W + i] == 0.0f) continue;
      if (i > 0) relax(i, j, -1, 0, d1);
      if (j > 0) relax(i, j, 0, -1, d1);
      if (i > 0 && j > 0) relax(i, j, -1, -1, d2);
      if (i + 1 < W && j > 0) relax(i, j, 1, -1, d2);
    }
  for (int j = H - 1; j >= 0; --j)
    for (int i = W - 1; i >= 0; --i)
    {
      if (dist[j * W + i] == 0.0f) continue;
      if (i + 1 < W) relax(i, j, 1, 0, d1);
      if (j + 1 < H) relax(i, j, 0, 1, d1);
      if (i + 1 < W && j + 1 < H) relax(i, j, 1, 1, d2);
      if (i > 0 && j + 1 < H) relax(i, j, -1, 1, d2);
    }

  const float occ_dist = static_cast<float>(P.inflation / P.res);
  nav_msgs::OccupancyGrid g;
  g.header.stamp = msg->header.stamp;
  g.header.frame_id = "task";
  g.info.resolution = P.res;
  g.info.width = W;
  g.info.height = H;
  g.info.origin.position.x = P.x_min;
  g.info.origin.position.y = P.y_min;
  g.info.origin.orientation.w = 1.0;
  g.data.resize(acc.size());
  for (size_t k = 0; k < acc.size(); ++k)
    g.data[k] = (dist[k] <= occ_dist) ? 100 : 0;

  pub.publish(g);
  ready = true;
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "grid_from_cloud");
  ros::NodeHandle nh, pnh("~");

  // 参数统一来自 config/grid.yaml（全局命名空间 grid/*）
  nh.param("grid/world_offset_x", P.world_offset_x, P.world_offset_x);
  nh.param("grid/resolution", P.res, P.res);
  nh.param("grid/x_min", P.x_min, P.x_min);
  nh.param("grid/x_max", P.x_max, P.x_max);
  nh.param("grid/y_min", P.y_min, P.y_min);
  nh.param("grid/y_max", P.y_max, P.y_max);
  nh.param("grid/z_min", P.z_min, P.z_min);
  nh.param("grid/z_max", P.z_max, P.z_max);
  nh.param("grid/inflation", P.inflation, P.inflation);
  nh.param("grid/keep_seconds", P.keep_seconds, P.keep_seconds);
  nh.param("grid/min_hits", P.min_hits, P.min_hits);

  pub = nh.advertise<nav_msgs::OccupancyGrid>("/obstacle_grid", 1);
  ros::Subscriber sub = nh.subscribe("/cloud_registered", 1, cloudCb);

  ROS_INFO("grid_from_cloud(累积+命中计数): %.0fm x %.0fm @ %.2fm, inflation=%.2fm, z=[%.2f,%.2f], min_hits=%d",
           P.x_max - P.x_min, P.y_max - P.y_min, P.res, P.inflation, P.z_min, P.z_max, P.min_hits);
  ros::spin();
  return 0;
}
