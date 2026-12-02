// 点云 → 2D 栅格（骨架）
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>

void cloud_cb(const sensor_msgs::PointCloud2::ConstPtr& msg)
{
  // TODO: 取高度带内的点，投影到 2D 栅格，发布 nav_msgs/OccupancyGrid
  ROS_INFO_THROTTLE(2.0, "收到点云: %dx%d", msg->width, msg->height);
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "grid_node");
  ros::NodeHandle nh;
  ros::Subscriber sub = nh.subscribe("/cloud_registered", 1, cloud_cb);
  ROS_INFO("grid_node ready（骨架）");
  ros::spin();
  return 0;
}
