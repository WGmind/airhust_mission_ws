// perception_node.cpp
//
// 作用：把 Livox 雷达点云统一转到 mavros 的 map 坐标系，然后做三件检测：
//   1) 避障：飞机正前方障碍物的方位角与距离
//   2) 穿门：门洞中心（x 取门所在墙面，y 取门洞中心）
//   3) 穿环：方环中心与环面法向
//
// 输入：
//   /livox/lidar                  livox_ros_driver2/CustomMsg（注意不是 PointCloud2）
//   /mavros/local_position/odom   飞机在 map 系的位姿
// 输出：
//   /perception/avoid_angle       障碍方位角（rad），无结果时为 nan
//   /perception/avoid_dist        障碍距离（m），无结果时为 nan
//   /perception/gate_center       门洞中心（geometry_msgs/Point），无结果时为 nan
//   /perception/ring_pose         环心 + 法向四元数，无结果时位置为 nan
//   /perception/debug_cloud       前方裁剪后的点云，给 rviz 看
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Float32.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/common/common.h>
#include <livox_ros_driver2/CustomMsg.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <numeric>
#include <vector>

#include "perception/perception.h"

// ---------- 全局状态 ----------

// TF 监听器由 main 创建，这里只存指针给回调用
tf2_ros::Buffer* tf_buffer_ptr = nullptr;

ros::Publisher pub_ring_pose;
ros::Publisher pub_avoid_angle;
ros::Publisher pub_avoid_dist;
ros::Publisher pub_gate_center;
ros::Publisher pub_debug_cloud;

// 飞机在 map 系的位置（只用到 x/y）
float cur_x = 0.0f, cur_y = 0.0f;
bool has_pose = false;

// 对外输出统一用任务书坐标（接口约定）。
// map/odom 系 = 任务书坐标 - (task_origin_x, task_origin_y)，
// 所以检测结果加上起飞点偏移后再发布。
float task_origin_x = 0.5f;
float task_origin_y = -4.0f;

// 近 2 秒点云累积（10 Hz × 20 帧）。环的上/下横管常被门洞上沿和雷达
// 垂直视场挡掉，单帧里只剩几段零散竖管；累积后两根竖管才连得起来。
std::deque<Cloud::Ptr> cloud_hist;
constexpr std::size_t kHistFrames = 20;

// 位置回调：存下当前位置，后面的裁剪窗口都跟着它走
void odomCb(const nav_msgs::Odometry::ConstPtr& msg) {
    cur_x = msg->pose.pose.position.x;
    cur_y = msg->pose.pose.position.y;
    has_pose = true;
}

// Livox 的原生消息转成 PCL 点云（reflectivity 存进 intensity）
void livoxToPCL(const livox_ros_driver2::CustomMsg& msg,
                pcl::PointCloud<pcl::PointXYZI>& cloud) {
    cloud.clear();
    cloud.reserve(msg.point_num);
    for (const auto& pt : msg.points) {
        pcl::PointXYZI p;
        p.x = pt.x;
        p.y = pt.y;
        p.z = pt.z;
        p.intensity = pt.reflectivity;
        cloud.push_back(p);
    }
    cloud.width = static_cast<std::uint32_t>(cloud.size());
    cloud.height = 1;
    cloud.is_dense = true;
}

// 找"门所在的那层墙面"。
// 先按 x 分桶取点数最多的若干个候选，再逐条判断：这条带在 y 上是否连成一片。
// 只看点数会被柱子骗——一排柱子点数也不少，但它们在 y 上只占几个格子，
// 而墙在 y 上几乎是连续的。所以最终按"占据率 × 跨度"打分。
float dominantPlaneX(const Cloud::ConstPtr& cloud, float res = 0.1f) {
    if (cloud->empty()) return std::nanf("");

    float xmin = 1e9f, xmax = -1e9f;
    for (const auto& p : cloud->points) {
        xmin = std::min(xmin, p.x);
        xmax = std::max(xmax, p.x);
    }
    const int n = std::max(1, static_cast<int>((xmax - xmin) / res) + 1);

    std::vector<int> count(n, 0);
    for (const auto& p : cloud->points) {
        const int i = std::min(n - 1, std::max(0, static_cast<int>((p.x - xmin) / res)));
        count[i]++;
    }

    std::vector<int> idx(n);
    for (int i = 0; i < n; ++i) idx[i] = i;
    const int cand = std::min(n, 12);
    std::partial_sort(idx.begin(), idx.begin() + cand, idx.end(),
                      [&count](int a, int b) { return count[a] > count[b]; });

    float best_score = 0.0f;
    float best_x = std::nanf("");
    for (int k = 0; k < cand; ++k) {
        const int b = idx[k];
        if (count[b] < 30) continue;

        const float x0 = xmin + b * res;
        const float x1 = x0 + res;

        float ylo = 1e9f, yhi = -1e9f;
        for (const auto& p : cloud->points) {
            if (p.x >= x0 && p.x < x1) {
                ylo = std::min(ylo, p.y);
                yhi = std::max(yhi, p.y);
            }
        }
        const float span = yhi - ylo;
        if (span < 1.0f) continue;                 // 墙至少 1 m 宽

        const float cell = 0.1f;
        const int m = std::max(1, static_cast<int>(span / cell) + 1);
        std::vector<char> occ(m, 0);
        for (const auto& p : cloud->points) {
            if (p.x >= x0 && p.x < x1) {
                const int j = std::min(m - 1, std::max(0, static_cast<int>((p.y - ylo) / cell)));
                occ[j] = 1;
            }
        }
        int filled = 0;
        for (char c : occ) {
            if (c) ++filled;
        }
        const float fill = static_cast<float>(filled) / m;
        if (fill < 0.55f) continue;                // 柱子在 y 上占不满

        const float score = fill * span;
        if (score > best_score) {
            best_score = score;
            best_x = x0 + 0.5f * res;
        }
    }
    return best_x;
}

// ---------- 主流程 ----------
// 每来一帧雷达点云：转坐标系 → 三段检测 → 发布结果
void cloudCb(const livox_ros_driver2::CustomMsg::ConstPtr& msg) {
    // 0. 前置条件：要有飞机位置（裁剪窗口以它为基准），也要有 TF
    if (!has_pose) {
        ROS_WARN_THROTTLE(1.0, "还没收到 odom，跳过这一帧");
        return;
    }
    if (!tf_buffer_ptr) return;

    // 1. CustomMsg → PCL（此时还在雷达自身坐标系 laser_livox）
    Cloud::Ptr cloud_lidar = pcl::make_shared<Cloud>();
    livoxToPCL(*msg, *cloud_lidar);
    if (cloud_lidar->empty()) {
        ROS_WARN_THROTTLE(1.0, "点云为空");
        return;
    }

    // 2. 包装成 PointCloud2，因为 tf2 的点云变换接口吃 ROS 消息
    sensor_msgs::PointCloud2 cloud_lidar_msg;
    pcl::toROSMsg(*cloud_lidar, cloud_lidar_msg);
    cloud_lidar_msg.header = msg->header;

    // 3. 转到 map 系。这一步依赖 mission.launch 里那条
    //    "map → iris::iris::livox_mid360::link" 的静态 TF，没有它整棵树是断的。
    sensor_msgs::PointCloud2 cloud_map_msg;
    try {
        geometry_msgs::TransformStamped tf = tf_buffer_ptr->lookupTransform(
            "map", msg->header.frame_id, ros::Time(0), ros::Duration(0.1));
        tf2::doTransform(cloud_lidar_msg, cloud_map_msg, tf);
    } catch (tf2::TransformException& ex) {
        ROS_WARN_THROTTLE(1.0, "TF failed: %s", ex.what());
        return;
    }

    // 4. 转回 PCL，后续检测都在这份 map 系点云上做
    pcl::fromROSMsg(cloud_map_msg, *latest_cloud);

    // 4.1 累积最近 2 秒。环/门是静态的，累积只增加密度，不会把结构抹开；
    //     避障仍用单帧 latest_cloud，保证反应速度。
    cloud_hist.push_back(pcl::make_shared<Cloud>(*latest_cloud));
    while (cloud_hist.size() > kHistFrames) {
        cloud_hist.pop_front();
    }
    Cloud::Ptr accum = pcl::make_shared<Cloud>();
    for (const auto& c : cloud_hist) {
        *accum += *c;
    }
    accum->width = static_cast<std::uint32_t>(accum->size());
    accum->height = 1;
    accum->is_dense = true;

    // ================= 避障 =================
    // 只看飞机前方一小块：x 从机头前 0.5 m 到 3 m，y 左右各 2 m，z 0.3~1.5 m
    Cloud::Ptr front = preprocess(latest_cloud,
                                  cur_x - 0.5f, cur_x + 3.0f,
                                  cur_y - 2.0f, cur_y + 2.0f,
                                  0.3f, 1.5f);

    float angle = std::nanf("");
    float dist = std::nanf("");
    if (!detectObstacle(front, cur_x, cur_y, angle, dist)) {
        angle = std::nanf("");
        dist = std::nanf("");
    }

    std_msgs::Float32 a_msg, d_msg;
    a_msg.data = angle;
    d_msg.data = dist;
    pub_avoid_angle.publish(a_msg);
    pub_avoid_dist.publish(d_msg);

    // ================= 穿门 =================
    // 门的位置每局随机，所以窗口跟着飞机向前开：前方 0.2~14 m、左右各 6 m。
    // 只裁任务书的门区（task x 8~12, y 0~-3），换算到 map 系是
    // x 7.5~11.5, y 4~1。窗口仍跟着飞机向前开，但必须夹在门区内：
    // 否则 14 m 的窗口会把 map x≈16.5 的右侧远墙当成"门所在墙面"。
    const float gate_x0 = std::max(cur_x + 0.2f, 7.0f);
    const float gate_x1 = std::min(cur_x + 14.0f, 12.0f);
    const float gate_y0 = std::max(cur_y - 6.0f, 0.7f);
    const float gate_y1 = std::min(cur_y + 6.0f, 4.3f);
    // 飞机越过门区后，裁剪窗口的上界会被门区上限夹到比下界还小，
    // CropBox 收到 min>max 会给出空点云。这里直接跳过，避免无意义检测。
    Cloud::Ptr gate_region = pcl::make_shared<Cloud>();
    if (gate_x1 > gate_x0 + 0.05f && gate_y1 > gate_y0 + 0.05f) {
        gate_region = preprocess(accum,
                                 gate_x0, gate_x1,
                                 gate_y0, gate_y1,
                                 0.3f, 2.5f);
    }

    // 关键：先锁定门所在那层墙面（x 的中位数），只在这一层里找门洞。
    // 否则视野里的柱子、空地都会算进"最大空白区间"，y 会来回跳。
    const float gate_plane_x = dominantPlaneX(gate_region);
    Cloud::Ptr gate_slab = pcl::make_shared<Cloud>();
    for (const auto& p : gate_region->points) {
        if (std::abs(p.x - gate_plane_x) < 0.35f) gate_slab->push_back(p);
    }
    gate_slab->width = static_cast<std::uint32_t>(gate_slab->size());
    gate_slab->height = 1;
    gate_slab->is_dense = true;

    float gate_y = std::nanf("");
    float gate_w = 0.0f;
    geometry_msgs::Point gate_msg;
    if (detectGate(gate_slab, gate_y, gate_w)) {
        gate_msg.x = gate_plane_x + task_origin_x;   // 门所在墙面（任务书坐标）
        gate_msg.y = gate_y + task_origin_y;         // 门洞中心
        gate_msg.z = 1.2f;           // 门洞中心高度（固定）
    } else {
        gate_msg.x = std::nanf("");
        gate_msg.y = std::nanf("");
        gate_msg.z = std::nanf("");
    }
    pub_gate_center.publish(gate_msg);

    // ================= 穿环 =================
    // 方环比门近，窗口收窄一些，避免整面墙混进来把空洞盖住。
    // 只裁任务书的环区（task x 8~12, y -6~-3），换算到 map 系是
    // x 7.5~11.5, y -2~1。原来 9 m 窗口在飞机靠后时会把远墙也框进来，
    // 远墙在 y-z 投影里正好把环洞填满。
    const float ring_x0 = std::max(cur_x + 0.2f, 7.0f);
    const float ring_x1 = std::min(cur_x + 9.0f, 12.0f);
    const float ring_y0 = std::max(cur_y - 2.0f, -2.3f);
    const float ring_y1 = std::min(cur_y + 2.0f, 1.3f);
    // 同理：越过环区后窗口失效，直接跳过
    Cloud::Ptr ring_region = pcl::make_shared<Cloud>();
    if (ring_x1 > ring_x0 + 0.05f && ring_y1 > ring_y0 + 0.05f) {
        ring_region = preprocess(accum,
                                 ring_x0, ring_x1,
                                 ring_y0, ring_y1,
                                 0.3f, 2.0f);
    }

    float rcx = std::nanf(""), rcy = std::nanf(""), rcz = std::nanf("");
    float rnx = 0.0f, rny = 0.0f, rnz = 0.0f;
    bool ring_found = detectRing(ring_region, rcx, rcy, rcz, rnx, rny, rnz);

    // 上下横管被门洞/视场挡住时，洞检测会失败，退到"两根竖管配对"
    if (!ring_found) {
        ring_found = detectRingPair(ring_region, rcx, rcy, rcz, rnx, rny, rnz);
        if (ring_found) {
            // 配对结果必须落在任务书的环区 y[-5.3, -3.7] 内（map = task - origin）
            const float ey0 = -5.3f - task_origin_y - 0.2f;
            const float ey1 = -3.7f - task_origin_y + 0.2f;
            if (rcy < ey0 || rcy > ey1) {
                ring_found = false;
            }
        }
    }

    geometry_msgs::PoseStamped ring_msg;
    ring_msg.header.stamp = ros::Time::now();
    ring_msg.header.frame_id = "map";
    if (ring_found) {
        ring_msg.pose.position.x = rcx + task_origin_x;
        ring_msg.pose.position.y = rcy + task_origin_y;
        ring_msg.pose.position.z = rcz;

        // 法向是环面朝向。用"从 +x 转到法向"的四元数表示，
        // 控制端拿它就能知道该从哪个方向穿过去。
        const Eigen::Vector3f from(1.0f, 0.0f, 0.0f);
        const Eigen::Vector3f to(rnx, rny, rnz);
        const Eigen::Quaternionf q = Eigen::Quaternionf::FromTwoVectors(from, to);
        ring_msg.pose.orientation.x = q.x();
        ring_msg.pose.orientation.y = q.y();
        ring_msg.pose.orientation.z = q.z();
        ring_msg.pose.orientation.w = q.w();
    } else {
        ring_msg.pose.position.x = std::nanf("");
        ring_msg.pose.position.y = std::nanf("");
        ring_msg.pose.position.z = std::nanf("");
        // 找不到时给单位四元数，避免发 NaN 四元数让下游 TF 报错
        ring_msg.pose.orientation.x = 0.0;
        ring_msg.pose.orientation.y = 0.0;
        ring_msg.pose.orientation.z = 0.0;
        ring_msg.pose.orientation.w = 1.0;
    }
    pub_ring_pose.publish(ring_msg);

    // ================= 调试点云 =================
    // 把避障用的前方点云发出去，rviz 里对着看裁剪范围对不对。
    sensor_msgs::PointCloud2 debug_msg;
    pcl::toROSMsg(*front, debug_msg);
    debug_msg.header.frame_id = "map";
    debug_msg.header.stamp = ros::Time::now();
    pub_debug_cloud.publish(debug_msg);

    // 一条汇总日志，2 秒最多刷一次，够看状态又不刷屏
    ROS_INFO_THROTTLE(2.0,
                      "avoid: angle=%.2f rad dist=%.2f m | gate: x=%.2f y=%.2f w=%.2f | ring: %s",
                      angle, dist, gate_msg.x, gate_y, gate_w,
                      ring_found ? "found" : "none");
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "perception_node");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    // 任务书坐标与 map/odom 的平移量（由 launch 传入）
    pnh.param("task_origin_x", task_origin_x, 0.5f);
    pnh.param("task_origin_y", task_origin_y, -4.0f);

    // TF 监听器要活到程序结束，所以放在 main 里
    tf2_ros::Buffer tf_buffer;
    tf2_ros::TransformListener tf_listener(tf_buffer);
    tf_buffer_ptr = &tf_buffer;

    ros::Subscriber sub_cloud = nh.subscribe("/livox/lidar", 1, cloudCb);
    ros::Subscriber sub_odom = nh.subscribe("/mavros/local_position/odom", 1, odomCb);

    pub_avoid_angle = nh.advertise<std_msgs::Float32>("/perception/avoid_angle", 1);
    pub_avoid_dist = nh.advertise<std_msgs::Float32>("/perception/avoid_dist", 1);
    pub_gate_center = nh.advertise<geometry_msgs::Point>("/perception/gate_center", 1);
    pub_ring_pose = nh.advertise<geometry_msgs::PoseStamped>("/perception/ring_pose", 1);
    pub_debug_cloud = nh.advertise<sensor_msgs::PointCloud2>("/perception/debug_cloud", 1);

    ROS_INFO("perception_node started");
    ros::spin();
    return 0;
}
