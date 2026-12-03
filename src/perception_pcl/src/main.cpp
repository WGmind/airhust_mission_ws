// main.cpp
#include <iostream>
#include "perception/perception.h"
#include <pcl/io/pcd_io.h>
#include <cmath>
int main(int argc, char** argv) {
    std::string input = (argc > 1) ? argv[1] : "demo_room.pcd";

    // ============ 读文件 ============
    Cloud::Ptr raw = pcl::make_shared<Cloud>();
    if (pcl::io::loadPCDFile(input, *raw) == -1) {
        std::cerr << "读文件失败: " << input << std::endl;
        return -1;
    }
    std::cout << "输入点数: " << raw->size() << std::endl;

    // ============ 测试 1：preprocess ============
    std::cout << "\n=== 测试 preprocess ===" << std::endl;
    Cloud::Ptr clean = preprocess(raw,
                                   1.0f, 6.0f,
                                  -4.0f, -2.0f,
                                   0.3f, 2.0f);
    std::cout << "处理后点数: " << clean->size() << std::endl;
    if (clean->empty()) {
        std::cerr << "处理结果为空，检查裁剪范围！" << std::endl;
    } else {
        pcl::io::savePCDFileBinary("preprocess_out.pcd", *clean);
        std::cout << "已保存 preprocess_out.pcd" << std::endl;
    }

    // ============ 测试 2：detectObstacle ============
    std::cout << "\n=== 测试 detectObstacle ===" << std::endl;
    Cloud::Ptr front = preprocess(raw,
                                   3.0f, 6.0f,
                                  -5.0f, -3.0f,
                                   0.3f, 1.5f);
    std::cout << "前方点数: " << front->size() << std::endl;

    float angle = 0.0f, dist = 0.0f;
    if (detectObstacle(front, 3.0f, -4.0f, angle, dist)) {
        std::cout << "建议角度: " << angle * 180.0f / M_PI << " 度\n";
        std::cout << "最近距离: " << dist << " 米\n";
    } else {
        std::cout << "没找到方向（前方点云为空？）\n";
    }

    // ============ 测试 3：detectGate（合成点云） ============
    std::cout << "\n=== 测试 detectGate（合成点云） ===" << std::endl;

    // 合成一个"门框"：
    //   y ∈ [-3.0, -2.2] 有点（左门框）
    //   y ∈ [-2.2, -0.8] 空（门洞）
    //   y ∈ [-0.8,  0.0] 有点（右门框）
    // 再加一层 z=2.0 的横梁点，模拟门框顶部
    Cloud::Ptr synthetic = pcl::make_shared<Cloud>();

    for (float y = -3.0f; y <= 0.0f; y += 0.02f) {
        bool is_gap = (y > -2.2f && y < -0.8f);
        if (is_gap) continue;

        pcl::PointXYZI p;
        p.x = 10.0f;
        p.y = y;
        p.z = 1.0f;
        p.intensity = 0;
        synthetic->push_back(p);

        p.z = 2.0f;   // 横梁高度
        synthetic->push_back(p);
    }

    std::cout << "合成点数: " << synthetic->size() << std::endl;

    float cy = 0.0f, w = 0.0f;
    if (detectGate(synthetic, cy, w)) {
        std::cout << "门洞中心 y: " << cy << " 米（期望 ≈ -1.5）\n";
        std::cout << "门洞宽度:   " << w  << " 米（期望 ≈ 1.3~1.4）\n";
    } else {
        std::cout << "没找到门洞（不该发生！）\n";
    }
    // ============ 测试 4：detectRing（合成点云） ============
    std::cout << "\n=== 测试 detectRing（合成点云） ===" << std::endl;

    // 合成一个方环：x=10 平面，y∈[-5,-4]，z∈[0.8,1.6]，框宽 5cm
    Cloud::Ptr ring_synthetic = pcl::make_shared<Cloud>();
    const float ring_x = 10.0f;
    const float y_min = -5.0f, y_max = -4.0f;
    const float z_min = 0.8f,  z_max = 1.6f;
    const float thick = 0.05f;

    // 左边框
    for (float y = y_min; y <= y_min + thick; y += 0.01f)
        for (float z = z_min; z <= z_max; z += 0.01f) {
            pcl::PointXYZI p; p.x = ring_x; p.y = y; p.z = z; p.intensity = 0;
            ring_synthetic->push_back(p);
        }
    // 右边框
    for (float y = y_max - thick; y <= y_max; y += 0.01f)
        for (float z = z_min; z <= z_max; z += 0.01f) {
            pcl::PointXYZI p; p.x = ring_x; p.y = y; p.z = z; p.intensity = 0;
            ring_synthetic->push_back(p);
        }
    // 上边框
    for (float y = y_min; y <= y_max; y += 0.01f)
        for (float z = z_max - thick; z <= z_max; z += 0.01f) {
            pcl::PointXYZI p; p.x = ring_x; p.y = y; p.z = z; p.intensity = 0;
            ring_synthetic->push_back(p);
        }
    // 下边框
    for (float y = y_min; y <= y_max; y += 0.01f)
        for (float z = z_min; z <= z_min + thick; z += 0.01f) {
            pcl::PointXYZI p; p.x = ring_x; p.y = y; p.z = z; p.intensity = 0;
            ring_synthetic->push_back(p);
        }

    std::cout << "合成环点数: " << ring_synthetic->size() << std::endl;

    float rcx=0, rcy=0, rcz=0, rnx=0, rny=0, rnz=0;
    if (detectRing(ring_synthetic, rcx, rcy, rcz, rnx, rny, rnz)) {
        std::cout << "环心: (" << rcx << ", " << rcy << ", " << rcz << ")\n";
        std::cout << "  期望 ≈ (10.0, -4.5, 1.2)\n";
        std::cout << "法向: (" << rnx << ", " << rny << ", " << rnz << ")\n";
        std::cout << "  期望 ≈ (1.0, 0.0, 0.0)\n";
    } else {
        std::cout << "没找到环（不该发生！）\n";
    }
    return 0;
}
