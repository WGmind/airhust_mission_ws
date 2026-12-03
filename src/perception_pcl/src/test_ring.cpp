// src/test_ring.cpp
#include <iostream>
#include <cmath>
#include "perception/perception.h"

int main() {
    // ============ 合成一个方环 ============
    // 环在 x=10 平面，y∈[-5,-4]，z∈[0.8,1.6]，框宽 5cm
    Cloud::Ptr ring = pcl::make_shared<Cloud>();

    const float ring_x = 10.0f;
    const float y_min  = -5.0f, y_max = -4.0f;
    const float z_min  =  0.8f, z_max =  1.6f;
    const float thick  =  0.05f;
    const float step   =  0.01f;

    // 左边框：y ∈ [y_min, y_min+thick]
    for (float y = y_min; y <= y_min + thick; y += step)
        for (float z = z_min; z <= z_max; z += step) {
            pcl::PointXYZI p;
            p.x = ring_x; p.y = y; p.z = z; p.intensity = 0;
            ring->push_back(p);
        }

    // 右边框：y ∈ [y_max-thick, y_max]
    for (float y = y_max - thick; y <= y_max; y += step)
        for (float z = z_min; z <= z_max; z += step) {
            pcl::PointXYZI p;
            p.x = ring_x; p.y = y; p.z = z; p.intensity = 0;
            ring->push_back(p);
        }

    // 下边框：z ∈ [z_min, z_min+thick]
    for (float y = y_min; y <= y_max; y += step)
        for (float z = z_min; z <= z_min + thick; z += step) {
            pcl::PointXYZI p;
            p.x = ring_x; p.y = y; p.z = z; p.intensity = 0;
            ring->push_back(p);
        }

    // 上边框：z ∈ [z_max-thick, z_max]
    for (float y = y_min; y <= y_max; y += step)
        for (float z = z_max - thick; z <= z_max; z += step) {
            pcl::PointXYZI p;
            p.x = ring_x; p.y = y; p.z = z; p.intensity = 0;
            ring->push_back(p);
        }

    std::cout << "合成环点数: " << ring->size() << std::endl;

    // ============ 调用 detectRing ============
    float cx = 0, cy = 0, cz = 0;
    float nx = 0, ny = 0, nz = 0;

    if (detectRing(ring, cx, cy, cz, nx, ny, nz)) {
        std::cout << "\n找到环！\n";
        std::cout << "环心: (" << cx << ", " << cy << ", " << cz << ")\n";
        std::cout << "  期望 ≈ (10.0, -4.5, 1.2)\n";
        std::cout << "法向: (" << nx << ", " << ny << ", " << nz << ")\n";
        std::cout << "  期望 ≈ (1.0, 0.0, 0.0)\n";

        // 误差检查
        float ecx = std::abs(cx - 10.0f);
        float ecy = std::abs(cy - (-4.5f));
        float ecz = std::abs(cz - 1.2f);
        std::cout << "\n误差: x=" << ecx << " y=" << ecy << " z=" << ecz << " 米\n";

        if (ecx < 0.1f && ecy < 0.1f && ecz < 0.1f) {
            std::cout << "✅ 环心误差 < 0.1m，测试通过\n";
            return 0;
        } else {
            std::cout << "❌ 环心误差 > 0.1m，检查 RANSAC 阈值或质心\n";
            return 1;
        }
    } else {
        std::cout << "\n❌ 没找到环\n";
        std::cout << "检查: 内点数是否 < 50、法向 |a| 是否 < 0.7\n";
        return 1;
    }
}
