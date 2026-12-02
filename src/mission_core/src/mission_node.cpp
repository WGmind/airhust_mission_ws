// 第五关总状态机骨架
// 阶段：0 待机 / 1 起飞 / 2 避障 / 3 穿门环 / 4 视觉 / 5 降落 / 6 结束
#include <ros/ros.h>
#include <std_msgs/String.h>
#include <mission_msgs/Phase.h>

static const uint8_t PHASE_IDLE     = 0;
static const uint8_t PHASE_TAKEOFF  = 1;
static const uint8_t PHASE_AVOID    = 2;
static const uint8_t PHASE_GATE     = 3;
static const uint8_t PHASE_VISION   = 4;
static const uint8_t PHASE_LAND     = 5;
static const uint8_t PHASE_DONE     = 6;

int main(int argc, char** argv)
{
  ros::init(argc, argv, "mission_node");
  ros::NodeHandle nh;

  ros::Publisher phase_pub = nh.advertise<mission_msgs::Phase>("/mission/phase", 10);
  ros::Rate rate(10);

  uint8_t phase = PHASE_IDLE;
  ROS_INFO("mission_node ready（骨架，等待实现）");

  while (ros::ok())
  {
    mission_msgs::Phase msg;
    msg.header.stamp = ros::Time::now();
    msg.phase = phase;
    msg.note = "skeleton";
    phase_pub.publish(msg);

    ros::spinOnce();
    rate.sleep();
  }
  return 0;
}
