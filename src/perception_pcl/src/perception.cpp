// perception.cpp
//
// 点云处理的具体算法，供 perception_node.cpp 调用：
//   preprocess()      按 x/y/z 范围裁剪 → 体素降采样 → 统计去噪
//   detectObstacle()  分扇区找最近障碍，输出方位角与距离
//   detectGate()      沿 y 做占据直方图，找最大的连续空白段（门洞）
//   detectRing()      在 y-z 投影上找"被点包住、尺寸像方环"的空洞
//
// 所有函数都在 map 坐标系下工作，输入输出单位都是米 / 弧度。
#include "perception/perception.h"
#include <pcl/filters/crop_box.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/passthrough.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/common/centroid.h>
#include <cmath>
#include <iostream>
#include <algorithm>
#include <vector>

// 全局变量的定义（只在这里定义一次）
Cloud::Ptr latest_cloud = pcl::make_shared<Cloud>();

// preprocess 的定义
Cloud::Ptr preprocess(const Cloud::ConstPtr& raw, float x_min,float x_max,float y_min,float y_max,float z_min,float z_max) {
    pcl::CropBox<pcl::PointXYZI> box;
    Cloud::Ptr tmp1=pcl::make_shared<Cloud>();
    Cloud::Ptr tmp2=pcl::make_shared<Cloud>();
    Cloud::Ptr result=pcl::make_shared<Cloud>();
    box.setInputCloud(raw);
    box.setMin(Eigen::Vector4f(x_min,y_min,z_min,1.0f));
    box.setMax(Eigen::Vector4f(x_max,y_max,z_max,1.0f));
    box.filter(*tmp1);
    pcl::VoxelGrid<pcl::PointXYZI> grid;
    grid.setInputCloud(tmp1);
    grid.setLeafSize(0.05f,0.05f,0.05f);
    grid.filter(*tmp2);
    pcl::StatisticalOutlierRemoval<pcl::PointXYZI> sor;
    sor.setInputCloud(tmp2);
    sor.setMeanK(20);
    sor.setStddevMulThresh(1.0);
    sor.filter(*result);
    return result;
}

// detectObstacle 的定义
bool detectObstacle(const Cloud::ConstPtr& cloud,float cur_x,float cur_y,float& suggested_angle,float& min_distance){
    if(cloud->empty()){
        return false;
    }
    const int N=36;
    std::vector<float> min_dist(N,10.0f);
    for(const auto& p : cloud->points){
        float dx=p.x-cur_x;
        float dy=p.y-cur_y;
        float ang=std::atan2(dy,dx);
        int idx=int((ang+M_PI)/(2*M_PI)*N)%N;
        float d =std::sqrt(dx*dx+dy*dy);
        min_dist[idx]=std::min(min_dist[idx],d);
    }
    int best=-1;
    float best_d =0.0f;
    for(int i=N/8;i<7*N/8;++i){//正前方是基准线(单位圆x轴)，向顺时针为负，逆时针为正
        if(min_dist[i]>best_d){
            best_d=min_dist[i];
            best=i;
        }
    }
    if(best<0){
        return false;
    }
    suggested_angle=(best+0.5f)/N*2.0f*M_PI-M_PI;//best+0.5取扇区中心，放置边界;
    // /N*2PI归至0~2PI;-PI回到-PI~PI;
    min_distance=best_d;
    return true;
}

// detectGate 的定义
bool detectGate(const Cloud::ConstPtr& cloud, float& center_y, float& width) {
    if (cloud->empty()) {
        return false;
    }

    // 这一段墙自己的 y 跨度
    float y_lo = cloud->points[0].y, y_hi = cloud->points[0].y;
    for (const auto& p : cloud->points) {
        y_lo = std::min(y_lo, p.y);
        y_hi = std::max(y_hi, p.y);
    }
    const float res = 0.05f;
    const int N = static_cast<int>((y_hi - y_lo) / res) + 1;
    if (N < 4) {
        return false;
    }

    std::vector<char> occupied(N, 0);
    for (const auto& p : cloud->points) {
        const int i = static_cast<int>((p.y - y_lo) / res);
        if (i >= 0 && i < N) {
            occupied[i] = 1;
        }
    }

    // 只认"左右都有墙"的空白段。
    // 贴着两端的空白不算门洞——那只是墙旁边的空地，左门/右门就是这种。
    int best_start = -1, best_len = 0;
    int cur_start = -1, cur_len = 0;
    for (int i = 0; i < N; ++i) {
        if (!occupied[i]) {
            if (cur_start < 0) cur_start = i;
            ++cur_len;
        } else {
            if (cur_start > 0 && cur_len > best_len) {
                best_len = cur_len;
                best_start = cur_start;
            }
            cur_start = -1;
            cur_len = 0;
        }
    }
    // 循环结束时若还有一段空白，它贴在右边界，直接丢掉

    const int min_gap_cells = static_cast<int>(0.5f / res);   // 门洞至少 0.5 m
    const int max_gap_cells = static_cast<int>(2.5f / res);
    if (best_start < 0 || best_len < min_gap_cells || best_len > max_gap_cells) {
        return false;   // 这段墙上没有可穿的门洞
    }

    const float y_left = y_lo + best_start * res;
    const float y_right = y_lo + (best_start + best_len) * res;
    center_y = 0.5f * (y_left + y_right);
    width = best_len * res;
    return true;
}

//detectRing
bool detectRing(const Cloud::ConstPtr& cloud,
                float& cx, float& cy, float& cz,
                float& nx, float& ny, float& nz)
{
    // 方环是细管焊的中空方框，平面拟合很容易被旁边的墙抢走，
    // 所以换个思路：在 y-z 平面投影，找一个"被点包住、尺寸约 1.0 x 0.75"的空洞。
    // 空洞中心就是环心。
    if (cloud->empty() || cloud->size() < 30) {
        return false;
    }

    float ymin = 1e9f, ymax = -1e9f, zmin = 1e9f, zmax = -1e9f;
    for (const auto& p : cloud->points) {
        ymin = std::min(ymin, p.y);
        ymax = std::max(ymax, p.y);
        zmin = std::min(zmin, p.z);
        zmax = std::max(zmax, p.z);
    }

    const float res = 0.05f;
    const int NY = static_cast<int>((ymax - ymin) / res) + 2;
    const int NZ = static_cast<int>((zmax - zmin) / res) + 2;
    if (NY < 4 || NZ < 4 || NY > 600 || NZ > 300) {
        return false;   // 范围太离谱，不像局部方框
    }

    std::vector<char> occ(static_cast<size_t>(NY) * NZ, 0);
    for (const auto& p : cloud->points) {
        const int iy = static_cast<int>((p.y - ymin) / res);
        const int iz = static_cast<int>((p.z - zmin) / res);
        if (iy >= 0 && iy < NY && iz >= 0 && iz < NZ) {
            occ[static_cast<size_t>(iz) * NY + iy] = 1;
        }
    }

    // 对空白格做连通域，挑出尺寸像方环内孔、且四周有点包住的那一个
    std::vector<int> label(static_cast<size_t>(NY) * NZ, -1);
    bool found = false;
    float best_area = 0.0f, best_y = 0.0f, best_z = 0.0f;

    for (int iz = 0; iz < NZ; ++iz) {
        for (int iy = 0; iy < NY; ++iy) {
            const size_t seed = static_cast<size_t>(iz) * NY + iy;
            if (occ[seed] || label[seed] >= 0) continue;
            if (iy < 1 || iy > NY - 2 || iz < 1 || iz > NZ - 2) continue;  // 贴着边界的是外部空白

            std::vector<size_t> q{seed};
            label[seed] = static_cast<int>(seed);
            int min_y = iy, max_y = iy, min_z = iz, max_z = iz;

            for (size_t k = 0; k < q.size(); ++k) {
                const size_t idx = q[k];
                const int cy_i = static_cast<int>(idx % NY);
                const int cz_i = static_cast<int>(idx / NY);
                min_y = std::min(min_y, cy_i); max_y = std::max(max_y, cy_i);
                min_z = std::min(min_z, cz_i); max_z = std::max(max_z, cz_i);

                const int nb[4][2] = {{0, 1}, {0, -1}, {1, 0}, {-1, 0}};
                for (const auto& d : nb) {
                    const int jy = cy_i + d[0];
                    const int jz = cz_i + d[1];
                    if (jy < 0 || jy >= NY || jz < 0 || jz >= NZ) continue;
                    const size_t jd = static_cast<size_t>(jz) * NY + jy;
                    if (occ[jd] || label[jd] >= 0) continue;
                    label[jd] = static_cast<int>(seed);
                    q.push_back(jd);
                }
            }

            // 贴到边界说明是外部空白，不是方框里的洞
            if (min_y < 1 || max_y > NY - 2 || min_z < 1 || max_z > NZ - 2) continue;

            const float dy = (max_y - min_y + 1) * res;
            const float dz = (max_z - min_z + 1) * res;
            if (dy < 0.5f || dy > 1.8f || dz < 0.3f || dz > 1.4f) continue;

            const float area = static_cast<float>(q.size()) * res * res;
            if (!found || area > best_area) {
                found = true;
                best_area = area;
                best_y = ymin + (min_y + max_y + 1) * 0.5f * res;
                best_z = zmin + (min_z + max_z + 1) * 0.5f * res;
            }
        }
    }

    if (!found) {
        return false;
    }

    // x 取空洞附近点云的中位数（环所在平面）
    std::vector<float> xs;
    for (const auto& p : cloud->points) {
        if (std::abs(p.y - best_y) < 0.9f && std::abs(p.z - best_z) < 0.7f) {
            xs.push_back(p.x);
        }
    }
    if (xs.empty()) {
        return false;
    }
    // x 取"离飞机最近的那一层"：从最小 x 起 0.3 m 以内算同一层，取它的中位。
    // 用中位数的话，环后面 0.2 m 处若有墙，中位数会落到两者中间。
    std::sort(xs.begin(), xs.end());
    const float x_near = xs.front();
    std::size_t end = 0;
    while (end < xs.size() && xs[end] - x_near < 0.3f) {
        ++end;
    }
    cx = xs[end / 2];
    cy = best_y;
    cz = best_z;
    nx = 1.0f; ny = 0.0f; nz = 0.0f;   // 环面垂直于 x 轴
    return true;
}
