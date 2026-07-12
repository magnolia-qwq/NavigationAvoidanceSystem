#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace nav {

// 原始 AIS 核心数据载体
struct AisData {
    uint32_t mmsi;      // 船舶唯一标识
    double sog;         // 对地航速 (比如单位：节 knots)
    double cog;         // 对地航向 (度 degrees)
    double hdg;         // 船首向 (度 degrees)
    double lon;         // 经度
    double lat;         // 纬度
    uint64_t timestamp; // 时间戳
};

// 经过投影和解算后，用于算法内部规划的船舶状态
struct ShipState {
    uint32_t mmsi;
    double x;           // 墨卡托投影后的 X 坐标 (米)
    double y;           // 墨卡托投影后的 Y 坐标 (米)
    double vx;          // X 轴方向速度分量 (米/秒)
    double vy;          // Y 轴方向速度分量 (米/秒)
    double heading;     // 船首向 (用于规则判断)
    uint64_t timestamp; // 同步时间
};

// 基础坐标点
struct Position {
    double x;
    double y;
};

// 航线结构体：包含一系列航路点和当前目标点的索引
struct Route {
    std::vector<Position> waypoints;
    size_t currentIndex = 0; // 当前正在驶向第几个航路点
    
    // 辅助函数：是否已经走完了所有航路点？
    bool isFinished() const {
        return currentIndex >= waypoints.size();
    }
    
    // 辅助函数：获取当前的目标航路点
    Position getCurrentWaypoint() const {
        if (isFinished()) return {0.0, 0.0}; // 走完则原地待命
        return waypoints[currentIndex];
    }
};

} // namespace nav