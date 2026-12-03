// 第五关总状态机骨架
// 坐标系约定见 include/coord.h 与 docs/接口约定.md
#include <ros/ros.h>
#include <mission_msgs/Phase.h>
#include <clocale>
#include "coord.h"

static const uint8_t PHASE_IDLE    = 0;
static const uint8_t PHASE_TAKEOFF = 1;
static const uint8_t PHASE_AVOID   = 2;
static const uint8_t PHASE_GATE    = 3;
static const uint8_t PHASE_VISION  = 4;
static const uint8_t PHASE_LAND    = 5;
static const uint8_t PHASE_DONE    = 6;

int main(int argc, char** argv)
{
  setlocale(LC_ALL, "");
  ros::init(argc, argv, "mission_node");
  ros::NodeHandle nh("~");

  CoordParams cp;
  nh.param("coord/task_origin_x", cp.task_origin_x, 0.5);
  nh.param("coord/task_origin_y", cp.task_origin_y, -4.0);
  nh.param("coord/world_offset_x", cp.world_offset_x, -10.0);

  ros::Publisher phase_pub = nh.advertise<mission_msgs::Phase>("/mission/phase", 10);
  ros::Rate rate(10);

  // 启动时打印一次三系换算，便于核对
  double ox, oy, wx, wy;
  taskToOdom(0.5, -4.0, ox, oy, cp);     // 起飞点
  taskToWorld(0.5, -4.0, wx, wy, cp);
  ROS_INFO("坐标约定：起飞点 task(0.5,-4) -> odom(%.2f,%.2f) / world(%.2f,%.2f)",
           ox, oy, wx, wy);
  ROS_INFO("避障区入口 task(1.0,0) -> odom(%.2f,%.2f)",
           oy * 0 + 1.0 - cp.task_origin_x, 0.0 - cp.task_origin_y);
  ROS_INFO("mission_node ready（骨架，阶段机待实现）");

  uint8_t phase = PHASE_IDLE;
  while (ros::ok())
  {
    mission_msgs::Phase msg;
    msg.header.stamp = ros::Time::now();
    msg.header.frame_id = "map";
    msg.phase = phase;
    msg.note = "skeleton";
    phase_pub.publish(msg);

    ros::spinOnce();
    rate.sleep();
  }
  return 0;
}
