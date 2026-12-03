#include "perception/perception.h"
#include <pcl/filters/crop_box.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/passthrough.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/common/centroid.h>
#include <cmath>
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
    if(cloud->empty()){
        return false;
    }
    const float y_min=-3.0f;
    const float y_max=0.0f;
    const float res = 0.05f;
    const int N= int((y_max-y_min)/res);
    std::vector<bool> occupied(N,false);
    for(const auto& p : cloud->points){
        int iy=int((p.y-y_min)/res);
        if(iy>=0&&iy<N){
            occupied[iy]=true;
        }
    }
    int best_start=-1,best_len=0;//最优区间：起点，长度
    int cur_start=-1,cur_len=0;//当前区间：起点，长度
    for(int i=0;i<N;i++){
        if(!occupied[i]){
            if(cur_start<0) cur_start=i;
            ++cur_len;
            if(cur_len>best_len){
                best_len=cur_len;
                best_start=cur_start;
            }
        }else{
            cur_start=-1;
            cur_len=0;
        }
    }
    const int min_gap_cells=10;
    if(best_len<min_gap_cells){
        return false;
    }
    float y_left=y_min+best_start*res;//还原为y坐标
    float y_right=y_min+(best_start+best_len)*res;
    center_y=(y_left+y_right)/2.0f;
    width=best_len*res;
    return true;
}
//detectRing
bool detectRing(const Cloud::ConstPtr& cloud,
                float& cx, float& cy, float& cz,
                float& nx, float& ny, float& nz)
{
    // 1. 点太少直接失败
    if (cloud->empty() || cloud->size() < 50) {
        return false;
    }

    // 2. RANSAC 拟合平面
    pcl::SACSegmentation<pcl::PointXYZI> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setDistanceThreshold(0.05);   // 5cm 内算内点
    seg.setMaxIterations(1000);
    seg.setInputCloud(cloud);

    auto inliers = pcl::make_shared<pcl::PointIndices>();
    pcl::ModelCoefficients coeffs;
    seg.segment(*inliers, coeffs);

    // 3. 内点太少，不是环
    if (inliers->indices.size() < 50 || coeffs.values.size() < 4) {
        return false;
    }

    // 4. 法向归一化
    float a = coeffs.values[0];
    float b = coeffs.values[1];
    float c = coeffs.values[2];
    float norm = std::sqrt(a*a + b*b + c*c);
    if (norm < 1e-6f) return false;
    a /= norm; b /= norm; c /= norm;

    // 5. 判断法向：环面垂直于 x 轴，|a| 应该最大
    //    如果拟合到地面（法向 0,0,1）或墙面（法向 0,1,0），|a| 小，拒绝
    if (std::abs(a) < 0.7f) {
        return false;
    }

    // 6. 统一法向朝 +x（飞机飞行方向）
    if (a < 0) { a = -a; b = -b; c = -c; }

    // 7. 内点质心 ≈ 环心
    Eigen::Vector4f centroid;
    pcl::compute3DCentroid(*cloud, inliers->indices, centroid);

    cx = centroid[0];
    cy = centroid[1];
    cz = centroid[2];
    nx = a; ny = b; nz = c;

    return true;
}

