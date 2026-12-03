// /cloud_registered (world 系 PointCloud2) -> /obstacle_grid (任务书坐标 OccupancyGrid)
// 格子里的"占用"= 障碍 + grid_inflation_（机体安全半径），mission_core 只在此基础上加 extra_inflation。
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/OccupancyGrid.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <cmath>
#include <vector>

struct Params
{
  double world_offset_x = -10.0;   // world_x = task_x + offset
  double res = 0.1;
  double x_min = 0.0, x_max = 17.0;
  double y_min = -8.0, y_max = 0.0;
  double z_min = 0.3, z_max = 1.6; // 参与避障的高度带
  double inflation = 0.25;         // 机体安全半径（不含柱半径）
  double rate = 10.0;
};

static Params P;
static ros::Publisher pub;
static bool has_data = false;

void cloudCb(const sensor_msgs::PointCloud2::ConstPtr& msg)
{
  pcl::PointCloud<pcl::PointXYZI> cloud;
  pcl::fromROSMsg(*msg, cloud);

  const int W = static_cast<int>(std::ceil((P.x_max - P.x_min) / P.res));
  const int H = static_cast<int>(std::ceil((P.y_max - P.y_min) / P.res));
  if (W <= 0 || H <= 0) return;

  std::vector<int8_t> data(static_cast<size_t>(W) * H, 0);

  for (const auto& p : cloud.points)
  {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
    if (p.z < P.z_min || p.z > P.z_max) continue;

    const double tx = p.x - P.world_offset_x;   // world -> task
    const double ty = p.y;
    const int i = static_cast<int>(std::floor((tx - P.x_min) / P.res));
    const int j = static_cast<int>(std::floor((ty - P.y_min) / P.res));
    if (i < 0 || i >= W || j < 0 || j >= H) continue;
    data[static_cast<size_t>(j) * W + i] = 100;
  }

  // 膨胀：把占用格向外扩 inflation（机体安全半径）
  const int r = static_cast<int>(std::ceil(P.inflation / P.res));
  if (r > 0)
  {
    std::vector<int8_t> out = data;
    for (int j = 0; j < H; ++j)
      for (int i = 0; i < W; ++i)
      {
        if (data[static_cast<size_t>(j) * W + i] == 0) continue;
        for (int dj = -r; dj <= r; ++dj)
          for (int di = -r; di <= r; ++di)
          {
            if (di * di + dj * dj > r * r) continue;
            const int a = i + di, b = j + dj;
            if (a < 0 || a >= W || b < 0 || b >= H) continue;
            out[static_cast<size_t>(b) * W + a] = 100;
          }
      }
    data.swap(out);
  }

  nav_msgs::OccupancyGrid g;
  g.header.stamp = msg->header.stamp;
  g.header.frame_id = "task";
  g.info.resolution = P.res;
  g.info.width = W;
  g.info.height = H;
  g.info.origin.position.x = P.x_min;
  g.info.origin.position.y = P.y_min;
  g.info.origin.orientation.w = 1.0;
  g.data = data;
  pub.publish(g);
  has_data = true;
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "grid_from_cloud");
  ros::NodeHandle nh, pnh("~");

  pnh.param("world_offset_x", P.world_offset_x, P.world_offset_x);
  pnh.param("resolution", P.res, P.res);
  pnh.param("x_min", P.x_min, P.x_min);
  pnh.param("x_max", P.x_max, P.x_max);
  pnh.param("y_min", P.y_min, P.y_min);
  pnh.param("y_max", P.y_max, P.y_max);
  pnh.param("z_min", P.z_min, P.z_min);
  pnh.param("z_max", P.z_max, P.z_max);
  pnh.param("inflation", P.inflation, P.inflation);

  pub = nh.advertise<nav_msgs::OccupancyGrid>("/obstacle_grid", 1);
  ros::Subscriber sub = nh.subscribe("/cloud_registered", 1, cloudCb);

  ROS_INFO("grid_from_cloud ready: %.1fm x %.1fm @ %.2fm, inflation=%.2fm, z=[%.2f,%.2f]",
           P.x_max - P.x_min, P.y_max - P.y_min, P.res, P.inflation, P.z_min, P.z_max);
  ros::spin();
  return 0;
}
