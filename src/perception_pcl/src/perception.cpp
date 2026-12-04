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
    Cloud::Ptr tmp1=pcl::make_shared<Cloud>();
    Cloud::Ptr tmp2=pcl::make_shared<Cloud>();
    Cloud::Ptr result=pcl::make_shared<Cloud>();
    // 空输入 / 空裁剪结果直接返回。否则 CropBox + SOR 会在空点云上
    // 反复打印 "Cannot create a KDTree with an empty input cloud!"。
    if (raw->empty()) {
        return result;
    }
    pcl::CropBox<pcl::PointXYZI> box;
    box.setInputCloud(raw);
    box.setMin(Eigen::Vector4f(x_min,y_min,z_min,1.0f));
    box.setMax(Eigen::Vector4f(x_max,y_max,z_max,1.0f));
    box.filter(*tmp1);
    if (tmp1->empty()) {
        return result;
    }
    pcl::VoxelGrid<pcl::PointXYZI> grid;
    grid.setInputCloud(tmp1);
    grid.setLeafSize(0.05f,0.05f,0.05f);
    grid.filter(*tmp2);
    // 点太少时 SOR 既没有统计意义，也容易在空/单点点云上建 KDTree 失败
    if (tmp2->size() < 20) {
        return tmp2;
    }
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

            // 左右和上边必须被封住；底边允许开口。
            // 雷达装在机身附近，方环的下横管常低于垂直视场，y-z 投影里
            // 只剩"上横管 + 两根竖管"的 U 形：洞顶被上管封住，底部开口。
            // 原来要求四周都封闭，导致这种情况永远被判成"外部空白"。
            if (min_y < 1 || max_y > NY - 2 || max_z > NZ - 2) continue;

            const bool open_bottom = (min_z < 1);
            const float dy = (max_y - min_y + 1) * res;
            if (dy < 0.5f || dy > 1.8f) continue;

            if (open_bottom) {
                // 开口向下时，要求洞顶上一行、左右各一列都基本被点占住，
                // 以此确认是方环的三条边，而不是两根柱子之间的空地。
                if (dy < 0.6f || dy > 1.4f) continue;

                const int top_row = max_z + 1;
                int top_hit = 0;
                for (int iy2 = min_y; iy2 <= max_y; ++iy2) {
                    if (occ[static_cast<size_t>(top_row) * NY + iy2]) ++top_hit;
                }
                if (top_hit * 2 < (max_y - min_y + 1)) continue;

                const int z_hi = std::min(NZ - 1, max_z + 1);
                int left_hit = 0, right_hit = 0;
                for (int iz2 = 0; iz2 <= z_hi; ++iz2) {
                    left_hit += occ[static_cast<size_t>(iz2) * NY + (min_y - 1)] ? 1 : 0;
                    right_hit += occ[static_cast<size_t>(iz2) * NY + (max_y + 1)] ? 1 : 0;
                }
                const int z_span = z_hi + 1;
                if (left_hit * 2 < z_span || right_hit * 2 < z_span) continue;
            } else {
                const float dz = (max_z - min_z + 1) * res;
                if (dz < 0.3f || dz > 1.4f) continue;
            }

            const float area = static_cast<float>(q.size()) * res * res;
            if (!found || area > best_area) {
                found = true;
                best_area = area;
                best_y = ymin + (min_y + max_y + 1) * 0.5f * res;
                // 开口向下时用洞顶反推环心：内孔高 0.75 m，环心 = 洞顶 - 0.375
                best_z = open_bottom
                             ? zmin + (max_z + 1) * res - 0.375f
                             : zmin + (min_z + max_z + 1) * 0.5f * res;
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

// detectRing 的兜底：只靠两根竖管配对。
//
// 实测里环前面常有一道门墙，雷达只能从门洞里看到环：
// 门洞上沿把环的上横管挡住，下横管又低于雷达垂直视场，
// y-z 投影里只剩两根竖管。此时"四周封住的洞"必然找不到，
// 改为找一对间距约一个环宽、x 基本相同的竖列，再确认中间是空的。
bool detectRingPair(const Cloud::ConstPtr& cloud,
                    float& cx, float& cy, float& cz,
                    float& nx, float& ny, float& nz) {
    if (cloud->empty() || cloud->size() < 50) {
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
    if (NY < 8 || NZ < 6 || NY > 600 || NZ > 300) {
        return false;
    }

    std::vector<char> occ(static_cast<size_t>(NY) * NZ, 0);
    std::vector<int> cnt(NY, 0), zlo(NY, NZ), zhi(NY, -1);
    for (const auto& p : cloud->points) {
        const int iy = static_cast<int>((p.y - ymin) / res);
        const int iz = static_cast<int>((p.z - zmin) / res);
        if (iy < 0 || iy >= NY || iz < 0 || iz >= NZ) continue;
        occ[static_cast<size_t>(iz) * NY + iy] = 1;
        ++cnt[iy];
        zlo[iy] = std::min(zlo[iy], iz);
        zhi[iy] = std::max(zhi[iy], iz);
    }

    float best_score = -1.0f;
    int bi = -1, bj = -1, bzl = 0, bzh = 0;
    for (int i = 0; i < NY; ++i) {
        if (cnt[i] < 3) continue;                 // 至少 0.15 m 的竖管
        for (int j = i + 1; j < NY; ++j) {
            const float sep = (j - i) * res;
            if (sep < 0.8f || sep > 1.3f) continue;
            if (cnt[j] < 3) continue;

            const int zl = std::max(zlo[i], zlo[j]);
            const int zh = std::min(zhi[i], zhi[j]);
            const int cells = zh - zl + 1;
            if (cells < 4) continue;              // 两根竖管的 z 重叠至少 0.2 m

            int hi = 0, hj = 0;
            int free_cells = 0, mid_cells = 0;
            for (int iz = zl; iz <= zh; ++iz) {
                hi += occ[static_cast<size_t>(iz) * NY + i] ? 1 : 0;
                hj += occ[static_cast<size_t>(iz) * NY + j] ? 1 : 0;
                for (int iy = i + 1; iy < j; ++iy) {
                    ++mid_cells;
                    if (!occ[static_cast<size_t>(iz) * NY + iy]) ++free_cells;
                }
            }
            if (hi * 2 < cells || hj * 2 < cells) continue;         // 两列要够连续
            if (mid_cells == 0 || free_cells * 10 < mid_cells * 8) continue;  // 中间 80% 是空的

            // 两根竖管要基本在同一个 x 平面；门墙边缘和环管通常差 0.4 m 以上
            std::vector<float> xi, xj;
            for (const auto& p : cloud->points) {
                const int iy = static_cast<int>((p.y - ymin) / res);
                const int iz = static_cast<int>((p.z - zmin) / res);
                if (iz < zl || iz > zh) continue;
                if (iy == i) xi.push_back(p.x);
                else if (iy == j) xj.push_back(p.x);
            }
            if (xi.empty() || xj.empty()) continue;
            std::sort(xi.begin(), xi.end());
            std::sort(xj.begin(), xj.end());
            const float mx = xi[xi.size() / 2];
            const float mj = xj[xj.size() / 2];
            const float dx = std::fabs(mx - mj);
            if (dx > 0.35f) continue;

            const float score = 2.0f * (1.0f - std::fabs(sep - 1.05f) / 0.30f) +
                                2.0f * (0.35f - dx) +
                                0.5f * cells * res;
            if (score > best_score) {
                best_score = score;
                bi = i; bj = j; bzl = zl; bzh = zh;
            }
        }
    }

    if (bi < 0) {
        return false;
    }

    // 用选中两列的 x 中位数做环面 x
    std::vector<float> xs;
    for (const auto& p : cloud->points) {
        const int iy = static_cast<int>((p.y - ymin) / res);
        const int iz = static_cast<int>((p.z - zmin) / res);
        if (iz < bzl || iz > bzh) continue;
        if (iy == bi || iy == bj) xs.push_back(p.x);
    }
    if (xs.empty()) {
        return false;
    }
    std::sort(xs.begin(), xs.end());

    cx = xs[xs.size() / 2];
    cy = ymin + (bi + bj + 1) * 0.5f * res;
    cz = zmin + (bzl + bzh + 1) * 0.5f * res;
    nx = 1.0f; ny = 0.0f; nz = 0.0f;
    return true;
}
