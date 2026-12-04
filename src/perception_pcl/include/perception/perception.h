#pragma once

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>

using Cloud = pcl::PointCloud<pcl::PointXYZI>;
extern Cloud::Ptr latest_cloud;   // ← 必须有
// 声明：只写函数名、参数、返回值，不写函数体
Cloud::Ptr preprocess(const Cloud::ConstPtr& raw,
                      float x_min, float x_max,
                      float y_min, float y_max,
                      float z_min, float z_max);

bool detectGate(const Cloud::ConstPtr& cloud,
                float& center_y, float& width);

bool detectObstacle(const Cloud::ConstPtr& cloud,
                    float cur_x, float cur_y,
                    float& suggested_angle,float& min_distance);
bool detectRing(const Cloud::ConstPtr& cloud,
                float& cx, float& cy, float& cz,
                float& nx, float& ny, float& nz);

// detectRing 的兜底：当环的上下横管被门洞/视场挡住，y-z 投影里只剩两根竖管时，
// 用"同 x、间距约一个环宽的两根竖管"配对求环心。
bool detectRingPair(const Cloud::ConstPtr& cloud,
                    float& cx, float& cy, float& cz,
                    float& nx, float& ny, float& nz);
