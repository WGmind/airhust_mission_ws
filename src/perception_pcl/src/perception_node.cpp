#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Float32.h>
#include <geometry_msgs/Point.h>
#include <nav_msgs/Odometry.h>
#include <pcl_conversions/pcl_conversions.h>
#include <cmath>
#include "perception/perception.h"
#include <geometry_msgs/PoseStamped.h>
#include <Eigen/Geometry>
#include <mission_msgs/GateInfo.h>
#include <mission_msgs/RingInfo.h>
#include <mission_msgs/ObstacleInfo.h>
// latest_cloud 在 perception.cpp 里定义，这里直接用（perception.h 里有 extern 声明）
ros::Publisher pub_ring_pose;
ros::Publisher pub_avoid_angle;
ros::Publisher pub_avoid_dist;
ros::Publisher pub_gate_center;
ros::Publisher pub_debug_cloud;
ros::Publisher pub_gate_info;
ros::Publisher pub_ring_info;
ros::Publisher pub_obstacle_info;

float cur_x = 0.0f, cur_y = 0.0f;
bool has_pose = false;

// 坐标约定（见 docs/接口约定.md）：
//   /cloud_registered 是 Gazebo world 系 -> 任务书坐标要 +(-world_offset_x)
//   odom 是 EKF 局部系 -> 任务书坐标要 + task_origin
double g_world_offset_x = -10.0;   // world_x = task_x + offset
double g_task_origin_x  = 0.5;
double g_task_origin_y  = -4.0;
double g_gate_x = 12.0;      // 门所在墙面 x（任务书坐标）
double g_gate_h = 2.0;       // 默认门高 [m]
double g_ring_inner_w = 1.0; // 方环内径宽 [m]
double g_ring_inner_h = 0.75;// 方环内径高 [m]

// 订阅当前位置（话题名按你们仿真实际改）
void odomCb(const nav_msgs::Odometry::ConstPtr& msg) {
    // odom(EKF 局部) -> 任务书坐标
    cur_x = static_cast<float>(msg->pose.pose.position.x + g_task_origin_x);
    cur_y = static_cast<float>(msg->pose.pose.position.y + g_task_origin_y);
    has_pose = true;
}

void cloudCb(const sensor_msgs::PointCloud2::ConstPtr& msg) {
    if (!has_pose) {
        ROS_WARN_THROTTLE(1.0, "还没收到 odom，跳过这一帧");
        return;
    }
    pcl::fromROSMsg(*msg, *latest_cloud);

    // world -> 任务书坐标：只平移 x（y 不变），一次处理全帧
    {
        const float dx = static_cast<float>(-g_world_offset_x);
        for (auto& p : latest_cloud->points) p.x += dx;
    }

    // ================= 避障 =================
    // 裁前方：以当前位置为中心
    Cloud::Ptr front = preprocess(latest_cloud,
                                  cur_x - 0.5f, cur_x + 3.0f,
                                  cur_y - 2.0f, cur_y + 2.0f,
                                  0.3f, 1.5f);

    float angle = std::nanf("");
    float dist  = std::nanf("");
    if (detectObstacle(front, cur_x, cur_y, angle, dist)) {
        // 有结果，直接用
    } else {
        angle = std::nanf("");
        dist  = std::nanf("");
    }

    std_msgs::Float32 a_msg, d_msg;
    a_msg.data = angle;
    d_msg.data = dist;
    pub_avoid_angle.publish(a_msg);
    pub_avoid_dist.publish(d_msg);

    // 合并版本（推荐下游用这个）
    mission_msgs::ObstacleInfo obs;
    obs.header.stamp = msg->header.stamp;
    obs.header.frame_id = "task";
    obs.angle = angle;
    obs.dist = dist;
    obs.valid = std::isfinite(angle) && std::isfinite(dist);
    pub_obstacle_info.publish(obs);

    // ================= 穿门 =================
    // 门在 x≈12，y ∈ [-3,0]，z ∈ [0.3,2]
    Cloud::Ptr gate_region = preprocess(latest_cloud,
                                        10.5f, 12.5f,
                                        -3.0f, 0.0f,
                                        0.3f, 2.0f);

    float cy = std::nanf("");
    float w  = 0.0f;
    geometry_msgs::Point gate_msg;
    if (detectGate(gate_region, cy, w)) {
        gate_msg.x = 11.5f;   // 门中心 x，按实际调
        gate_msg.y = cy;
        gate_msg.z = 1.2f;
    } else {
        gate_msg.x = std::nanf("");
        gate_msg.y = std::nanf("");
        gate_msg.z = std::nanf("");
    }
    pub_gate_center.publish(gate_msg);

    mission_msgs::GateInfo gate;
    gate.header.stamp = msg->header.stamp;
    gate.header.frame_id = "task";
    gate.center.x = static_cast<float>(g_gate_x);
    gate.center.y = cy;
    gate.center.z = 1.2f;
    gate.normal.x = 1.0f;   // 门面朝 ±x，穿行方向 +x
    gate.normal.y = 0.0f;
    gate.normal.z = 0.0f;
    gate.width = w;
    gate.height = static_cast<float>(g_gate_h);
    gate.valid = std::isfinite(cy) && w > 0.3f;
    if (!gate.valid) { gate.center.x = gate.center.y = gate.center.z = std::nanf(""); }
    pub_gate_info.publish(gate);
    // ================= 穿环 =================
    // 环区：x ∈ [9, 11.5]，y ∈ [-5.3, -3.7]，z ∈ [0.3, 2]
    Cloud::Ptr ring_region = preprocess(latest_cloud,
                                        8.5f, 12.0f,     // x 范围
                                       -5.5f, -3.5f,     // y 范围
                                        0.3f, 2.0f);     // z 范围

    float rcx = std::nanf(""), rcy = std::nanf(""), rcz = std::nanf("");
    float rnx = 0, rny = 0, rnz = 0;
    bool ring_found = detectRing(ring_region, rcx, rcy, rcz, rnx, rny, rnz);

    geometry_msgs::PoseStamped ring_msg;
ring_msg.header.stamp = ros::Time::now();
ring_msg.header.frame_id = msg->header.frame_id;
if (ring_found) {
    ring_msg.pose.position.x = rcx;
    ring_msg.pose.position.y = rcy;
    ring_msg.pose.position.z = rcz;

    // 法向 (rnx, rny, rnz) 转四元数
    // 表示"从 +x 方向转到法向方向"的旋转
    Eigen::Vector3f from(1.0f, 0.0f, 0.0f);
    Eigen::Vector3f to(rnx, rny, rnz);
    Eigen::Quaternionf q = Eigen::Quaternionf::FromTwoVectors(from, to);
    ring_msg.pose.orientation.x = q.x();
    ring_msg.pose.orientation.y = q.y();
    ring_msg.pose.orientation.z = q.z();
    ring_msg.pose.orientation.w = q.w();
} else {
    ring_msg.pose.position.x = std::nanf("");
    ring_msg.pose.position.y = std::nanf("");
    ring_msg.pose.position.z = std::nanf("");
    // 找不到时给单位四元数，避免 NaN 四元数导致 TF 报错
    ring_msg.pose.orientation.x = 0.0;
    ring_msg.pose.orientation.y = 0.0;
    ring_msg.pose.orientation.z = 0.0;
    ring_msg.pose.orientation.w = 1.0;
}
pub_ring_pose.publish(ring_msg);

    mission_msgs::RingInfo ring;
    ring.header.stamp = msg->header.stamp;
    ring.header.frame_id = "task";
    ring.center.x = rcx; ring.center.y = rcy; ring.center.z = rcz;
    ring.normal.x = rnx; ring.normal.y = rny; ring.normal.z = rnz;
    ring.inner_w = static_cast<float>(g_ring_inner_w);
    ring.inner_h = static_cast<float>(g_ring_inner_h);
    ring.valid = ring_found;
    pub_ring_info.publish(ring);
    // ================= 调试点云 =================
    sensor_msgs::PointCloud2 debug_msg;
    pcl::toROSMsg(*front, debug_msg);
    debug_msg.header = msg->header;
    pub_debug_cloud.publish(debug_msg);

    ROS_INFO_THROTTLE(2.0, "avoid: angle=%.2f rad dist=%.2f m | gate: y=%.2f w=%.2f",
                      angle, dist, cy, w);
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "perception_node");
    ros::NodeHandle nh;

    nh.param("world_offset_x", g_world_offset_x, g_world_offset_x);
    nh.param("task_origin_x", g_task_origin_x, g_task_origin_x);
    nh.param("task_origin_y", g_task_origin_y, g_task_origin_y);
    ROS_INFO("坐标约定：world_offset_x=%.2f task_origin=(%.2f, %.2f)",
             g_world_offset_x, g_task_origin_x, g_task_origin_y);

    ros::Subscriber sub_cloud = nh.subscribe("/cloud_registered", 1, cloudCb);
    ros::Subscriber sub_odom  = nh.subscribe("/mavros/local_position/odom", 1, odomCb);

    pub_avoid_angle = nh.advertise<std_msgs::Float32>("/perception/avoid_angle", 1);
    pub_avoid_dist  = nh.advertise<std_msgs::Float32>("/perception/avoid_dist", 1);
    pub_gate_center = nh.advertise<geometry_msgs::Point>("/perception/gate_center", 1);
    pub_ring_pose   = nh.advertise<geometry_msgs::PoseStamped>("/perception/ring_pose", 1);
    pub_debug_cloud = nh.advertise<sensor_msgs::PointCloud2>("/perception/debug_cloud", 1);
    pub_gate_info    = nh.advertise<mission_msgs::GateInfo>("/perception/gate", 1);
    pub_ring_info    = nh.advertise<mission_msgs::RingInfo>("/perception/ring", 1);
    pub_obstacle_info= nh.advertise<mission_msgs::ObstacleInfo>("/perception/obstacle", 1);
    nh.param("gate_x", g_gate_x, g_gate_x);
    nh.param("gate_height", g_gate_h, g_gate_h);
    nh.param("ring_inner_w", g_ring_inner_w, g_ring_inner_w);
    nh.param("ring_inner_h", g_ring_inner_h, g_ring_inner_h);

    ROS_INFO("perception_node started");
    ros::spin();
    return 0;
}
