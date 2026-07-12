#pragma once
#include "core/DataModels.h"
#include <string>

namespace nav {

// 系统的核心状态机枚举
enum class SystemState {
    NORMAL,         // 正常航行 / 准备复航
    VO_AVOIDING,    // 紧急避让中 (反应式)
    AGA_AVOIDING    // 战略避让中 (规划式)
};

// 输出给底层控制模块的指令
struct AvoidanceCommand {
    double targetHeading; // 建议打舵后的目标航向
    double targetSpeed;   // 建议航速
    std::string message;  // 系统状态播报
    std::vector<Position> path; // 加这一行
};

class AvoidanceSystem {
public:
    AvoidanceSystem();

    // 核心心跳函数：每帧调用一次
    AvoidanceCommand update(uint64_t currentTimestamp, 
                            const ShipState& rawOwn, 
                            const ShipState& rawTarget,
                            Route& ownRoute);


private:
    SystemState currentState;

    // 系统级阈值参数
    const double SAFE_RADIUS = 1000.0;    // 安全半径 (m)
    const double RISK_TCPA_MAX = 1800.0;  // 战略报警时间窗 (比如 30 分钟)
    const double CRITICAL_TCPA = 300.0;   // 紧急报警时间窗 (比如 5 分钟)
    const double CRITICAL_DIST = 5000.0;  // 紧急报警距离 (比如 5 公里)

    std::vector<Position> activeAgaPath; // 大脑的短期记忆：存储当前正在执行的 AGA 航线

    // 航位推算：时间同步
    ShipState alignTime(const ShipState& ship, uint64_t targetTime);

    // 【新增】判断 AGA 轨迹是否执行完毕 (本版为结构预留)
    bool isAgaTrajectoryFinished(const ShipState& own);

    // 计算本船指向目标航路点的方位角 (导航标准：正北为0，顺时针)
    double calculateHeadingToWaypoint(const ShipState& own, const Position& target);
    
    // 检查是否到达当前航路点，如果到达则自动切换下一个
    void checkWaypointArrival(const ShipState& own, Route& route);
};

} // namespace nav