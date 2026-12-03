// 开发期真值栅格：把 /gazebo/model_states 里的柱子转成 /obstacle_grid。
// 用途：队友的 perception_pcl 还没就绪时，让 mission_core 按约定接口先跑起来。
// 正式比赛请换成 perception_pcl 的点云栅格，接口不变。
#include <ros/ros.h>

#include <gazebo_msgs/ModelStates.h>
#include <nav_msgs/OccupancyGrid.h>

#include <cmath>
#include <string>
#include <vector>

namespace {

struct Params {
  double world_offset_x = -10.0;
  double res = 0.1;
  double x_min = 0.0, x_max = 17.0;
  double y_min = -8.0, y_max = 0.0;
  double inflation = 0.25;     // 机体安全半径（不含柱子半径）
  double pillar_radius = 0.1;
  double rate = 10.0;
};

Params P;
ros::Publisher pub;

void markCircle(std::vector<int8_t>& data, int W, int H,
                double cx, double cy, double r) {
  const int i0 = static_cast<int>(std::floor((cx - r - P.x_min) / P.res));
  const int i1 = static_cast<int>(std::ceil((cx + r - P.x_min) / P.res));
  const int j0 = static_cast<int>(std::floor((cy - r - P.y_min) / P.res));
  const int j1 = static_cast<int>(std::ceil((cy + r - P.y_min) / P.res));
  for (int j = j0; j <= j1; ++j) {
    if (j < 0 || j >= H) continue;
    const double y = P.y_min + (j + 0.5) * P.res;
    for (int i = i0; i <= i1; ++i) {
      if (i < 0 || i >= W) continue;
      const double x = P.x_min + (i + 0.5) * P.res;
      if (std::hypot(x - cx, y - cy) <= r) data[j * W + i] = 100;
    }
  }
}

void onModels(const gazebo_msgs::ModelStates::ConstPtr& msg) {
  const int W = static_cast<int>(std::lround((P.x_max - P.x_min) / P.res));
  const int H = static_cast<int>(std::lround((P.y_max - P.y_min) / P.res));
  if (W <= 0 || H <= 0) return;

  std::vector<int8_t> data(static_cast<size_t>(W) * H, 0);

  // 场地边界当墙：任务书 x 0/17、y 0/-8
  const int margin = static_cast<int>(std::ceil(P.inflation / P.res));
  for (int j = 0; j < H; ++j) {
    for (int i = 0; i < W; ++i) {
      if (i < margin || i >= W - margin || j < margin || j >= H - margin) {
        data[j * W + i] = 100;
      }
    }
  }

  // 柱子：world -> task 只需 x 偏移
  for (size_t k = 0; k < msg->name.size() && k < msg->pose.size(); ++k) {
    const std::string& name = msg->name[k];
    if (name.rfind("pillar", 0) != 0) continue;
    const double tx = msg->pose[k].position.x - P.world_offset_x;
    const double ty = msg->pose[k].position.y;
    markCircle(data, W, H, tx, ty, P.pillar_radius + P.inflation);
  }

  nav_msgs::OccupancyGrid grid;
  grid.header.stamp = ros::Time::now();
  grid.header.frame_id = "map";
  grid.info.resolution = P.res;
  grid.info.width = W;
  grid.info.height = H;
  grid.info.origin.position.x = P.x_min;
  grid.info.origin.position.y = P.y_min;
  grid.info.origin.orientation.w = 1.0;
  grid.data = std::move(data);
  pub.publish(grid);
}

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "truth_grid_node");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  pnh.param("world_offset_x", P.world_offset_x, P.world_offset_x);
  pnh.param("resolution", P.res, P.res);
  pnh.param("x_min", P.x_min, P.x_min);
  pnh.param("x_max", P.x_max, P.x_max);
  pnh.param("y_min", P.y_min, P.y_min);
  pnh.param("y_max", P.y_max, P.y_max);
  pnh.param("inflation", P.inflation, P.inflation);
  pnh.param("pillar_radius", P.pillar_radius, P.pillar_radius);
  pnh.param("rate", P.rate, P.rate);

  pub = nh.advertise<nav_msgs::OccupancyGrid>("/obstacle_grid", 1);
  ros::Subscriber sub = nh.subscribe("/gazebo/model_states", 1, onModels);

  ROS_INFO("truth_grid_node: %.2f m 栅格，膨胀 %.2f m，订阅 /gazebo/model_states -> /obstacle_grid",
           P.res, P.inflation);

  ros::Rate rate(P.rate);
  while (ros::ok()) {
    ros::spinOnce();
    rate.sleep();
  }
  return 0;
}
