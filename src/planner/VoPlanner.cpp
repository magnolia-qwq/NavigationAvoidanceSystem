#include "planner/VoPlanner.h"
#include <cmath>
#include <iostream>

namespace nav {

// 常量定义
constexpr double PI = 3.14159265358979323846;
constexpr double DEG_TO_RAD = PI / 180.0;
constexpr double RAD_TO_DEG = 180.0 / PI;

bool VoPlanner::isInsideVO(const ShipState& own, const ShipState& target, 
                           double candVx, double candVy, double safeRadius) {
    // 相对位置 (P_AB)
    double dx = target.x - own.x;
    double dy = target.y - own.y;

    // 相对速度 (V_rel = V_cand - V_target)
    // 注意 VO 里我们是主动方，把目标船当作带速度的障碍物
    double dvx = candVx - target.vx;
    double dvy = candVy - target.vy;

    double distSq = dx * dx + dy * dy;
    double rSq = safeRadius * safeRadius;

    // 如果两船当前距离已经小于安全半径，直接处于碰撞状态
    if (distSq <= rSq) return true; 

    // 计算点积 P_AB · V_rel
    double dotProduct = dx * dvx + dy * dvy;

    // 条件1：相对速度必须是朝着目标方向的 (点积 > 0)
    if (dotProduct <= 0) return false;

    // 条件2：相对速度向量是否切入圆锥 (纯乘法，无除法，无三角函数，无开方)
    double vRelSq = dvx * dvx + dvy * dvy;
    
    // 判别式化简结果
    return (dotProduct * dotProduct) >= (vRelSq * (distSq - rSq));
}

double VoPlanner::planSafeHeading(const ShipState& own, const ShipState& target, 
                                  AvoidanceAction action, double safeRadius) {
    // 如果 COLREGs 判断不需要避让，或者目标太远，直接保持原航向
    if (action == AvoidanceAction::STAND_ON) {
        return own.heading;
    }

    // 本船当前航速 (保持航速不变，只改变航向)
    double speed = std::sqrt(own.vx * own.vx + own.vy * own.vy);
    if (speed < 0.1) return own.heading; // 船停着就不需要改向了

    // 确定搜索方向：TURN_RIGHT 为正，TURN_LEFT 为负
    double searchDirection = (action == AvoidanceAction::TURN_RIGHT) ? 1.0 : -1.0;
    
    // 搜索步长和最大搜索角度 (比如每次步进 2 度，最多搜 90 度)
    double stepDeg = 2.0;
    double maxSearchDeg = 90.0;

    // 从当前航向开始搜索
    for (double delta = stepDeg; delta <= maxSearchDeg; delta += stepDeg) {
        // 计算候选航向
        double candHeading = own.heading + (searchDirection * delta);
        
        // 将候选航向转回 Vx, Vy 向量 (这里只需要算一次 sin/cos)
        double candHeadingRad = candHeading * DEG_TO_RAD;
        double candVx = speed * std::sin(candHeadingRad);
        double candVy = speed * std::cos(candHeadingRad);

        // 如果这个候选速度不在 VO 区域内，这就是我们要找的最优解！
        if (!isInsideVO(own, target, candVx, candVy, safeRadius)) {
            // 归一化航向到 0~360
            while (candHeading < 0) candHeading += 360.0;
            while (candHeading >= 360.0) candHeading -= 360.0;
            return candHeading;
        }
    }

    // 如果搜遍了 90 度都没找到安全航向（极端情况），返回最大偏转角
    double fallbackHeading = own.heading + (searchDirection * maxSearchDeg);
    while (fallbackHeading < 0) fallbackHeading += 360.0;
    while (fallbackHeading >= 360.0) fallbackHeading -= 360.0;
    
    std::cout << "[VO Warning] Cannot find safe heading within " << maxSearchDeg << " degrees!" << std::endl;
    return fallbackHeading;
}

} // namespace nav