#include <iostream>
#include <iomanip>
#include <cmath>
#include "core/AvoidanceSystem.h"
#include "core/DataModels.h"

// 兼容部分环境没有 M_PI 的问题
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

using namespace nav;

int main() {
    std::cout << "=== MASS FSM & AGA Navigation Test ===\n";

    AvoidanceSystem brain;

    // 1. 初始化本船 (模拟自身的 AIS/GPS 数据)
    // 坐标(0,0)，正北航向(0度)，速度 10m/s
    ShipState ownShip = {1, 0.0, 0.0, 0.0, 10.0, 0.0, 0};

    // 2. 注入全局航线 (Waypoints)
    Route myRoute;
    myRoute.waypoints = {
        {0.0, 5000.0},    // 第一个点：正北 5 公里
        {5000.0, 5000.0}  // 第二个点：向东折 5 公里
    };

    // 3. 初始化目标船 (模拟接收到的外部 AIS 数据)
    // 放在右前方 8km 处，以 15m/s 的速度向西横穿，逼迫本船进入 AGA
    ShipState targetShip = {2, 0.0, 8000.0, 0.0, -15.0, 180.0, 0};

    // 打印表头
    std::cout << std::left 
              << std::setw(6)  << "Time" 
              << std::setw(18) << "Own(X, Y)" 
              << std::setw(12) << "Heading" 
              << "System_Message" << std::endl;
    std::cout << std::string(80, '-') << std::endl;

    // 4. 闭环仿真主循环 (步长 dt = 10秒)
    double dt = 10.0;
    for (uint64_t t = 0; t <= 2000; t += dt) {
        ownShip.timestamp = t;
        targetShip.timestamp = t;

        // 【核心调用】：把感知数据喂给大脑
        AvoidanceCommand cmd = brain.update(t, ownShip, targetShip, myRoute);

        // ================= 新增：抓取第一帧生成的 AGA 路径供 Python 绘图 =================
        static bool pathPrinted = false;
        if (!cmd.path.empty() && !pathPrinted) {
            std::cout << "\n\n=============== PYTHON PLOT DATA ===============" << std::endl;
            std::cout << "own_start = (" << ownShip.x << ", " << ownShip.y << ")" << std::endl;
            std::cout << "target_start = (" << targetShip.x << ", " << targetShip.y << ")" << std::endl;
            std::cout << "target_v = (" << targetShip.vx << ", " << targetShip.vy << ")" << std::endl;
            std::cout << "aga_path = [";
            for (const auto& p : cmd.path) {
                std::cout << "(" << p.x << ", " << p.y << "), ";
            }
            std::cout << "]\n================================================\n\n";
            pathPrinted = true; // 只打印一次
        }
        // ==============================================================================

        // 打印当前状态
        std::cout << std::left 
                  << std::setw(6)  << t 
                  << "[" << std::setw(5) << std::fixed << std::setprecision(0) << ownShip.x << ", " 
                         << std::setw(5) << ownShip.y << "]  " 
                  << std::setw(12) << std::fixed << std::setprecision(1) << cmd.targetHeading 
                  << cmd.message << std::endl;
                    if (!cmd.path.empty()) std::cout << " (Path points: " << cmd.path.size() << ")";

        // 【物理执行】：根据大脑下达的 heading 更新本船的运动学状态
        ownShip.heading = cmd.targetHeading;
        double speed = cmd.targetSpeed;
        
        // 航海坐标系：0度为正北(Y轴正向)，顺时针增加
        double rad = ownShip.heading * M_PI / 180.0;
        ownShip.vx = speed * std::sin(rad);
        ownShip.vy = speed * std::cos(rad);

        // 位置平移
        ownShip.x += ownShip.vx * dt;
        ownShip.y += ownShip.vy * dt;
        targetShip.x += targetShip.vx * dt;
        targetShip.y += targetShip.vy * dt;
        
        // 走完航线就停止测试
        if (myRoute.isFinished()) {
            std::cout << "\n>>> Navigation Finished! <<<\n";
            break;
        }
    }

    return 0;
}