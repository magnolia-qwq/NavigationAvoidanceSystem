#include "core/AvoidanceSystem.h"
#include "evaluation/RiskEvaluator.h"
#include "evaluation/Colregs.h"
#include "planner/VoPlanner.h"
#include "planner/AgaPlanner.h"

#define _USE_MATH_DEFINES
#include <cmath>


namespace nav {

AvoidanceSystem::AvoidanceSystem() : currentState(SystemState::NORMAL) {}

ShipState AvoidanceSystem::alignTime(const ShipState& ship, uint64_t targetTime) {
    ShipState aligned = ship;
    if (targetTime > ship.timestamp) {
        double dt = static_cast<double>(targetTime - ship.timestamp);
        aligned.x += ship.vx * dt;
        aligned.y += ship.vy * dt;
        aligned.timestamp = targetTime;
    }
    return aligned;
}

bool AvoidanceSystem::isAgaTrajectoryFinished(const ShipState& own) {
    if (activeAgaPath.empty()) return false; 

    Position finalPoint = activeAgaPath.back();
    double dx = finalPoint.x - own.x;
    double dy = finalPoint.y - own.y;
    
    if (std::sqrt(dx * dx + dy * dy) < 50.0) {
        return true; 
    }
    return false;
}

AvoidanceCommand AvoidanceSystem::update(uint64_t currentTimestamp, 
                                         const ShipState& rawOwn, 
                                         const ShipState& rawTarget,
                                         Route& ownRoute) 
{
    // 初始化默认指令为保持当前状态
    AvoidanceCommand cmd = {rawOwn.heading, std::sqrt(rawOwn.vx * rawOwn.vx + rawOwn.vy * rawOwn.vy), ""};

    // 0. 感知层：时间对齐与客观风险计算
    ShipState own = alignTime(rawOwn, currentTimestamp);
    ShipState target = alignTime(rawTarget, currentTimestamp);

    // 【修复】：在进行任何规划前，先检查是否已经到达当前航路点，更新 currentIndex！
    checkWaypointArrival(own, ownRoute);

    // 纯粹的 CPA 计算，彻底摒弃静态物理距离的干扰！
    CpaResult cpa = RiskEvaluator::calculateCpa(own, target);

    // ====================================================
    // STEP 1: 状态退出检查 (检查是否可以降级回 NORMAL)
    // ====================================================
    if (currentState == SystemState::VO_AVOIDING) {
        // VO 退出：目标船彻底过去 (基于纯 CPA 判断)
        if (RiskEvaluator::isTargetPassed(cpa, SAFE_RADIUS)) {
            currentState = SystemState::NORMAL;
        }
    } 
    else if (currentState == SystemState::AGA_AVOIDING) {
        // AGA 退出：轨迹走完了，或者目标船作妖导致突发新危险！
        bool trajectoryFinished = isAgaTrajectoryFinished(own);
        bool newRiskEmerges = false; //RiskEvaluator::isHighRisk(cpa, SAFE_RADIUS, CRITICAL_TCPA)
        
        if (trajectoryFinished || newRiskEmerges) {
            currentState = SystemState::NORMAL;
            activeAgaPath.clear();
        }
    }

    // ====================================================
    // STEP 2: 状态进入检查 (仅在 NORMAL 状态下扫描风险)
    // ====================================================
    if (currentState == SystemState::NORMAL) {
        if (RiskEvaluator::hasCollisionRisk(cpa, SAFE_RADIUS, RISK_TCPA_MAX)) {
            // 一旦有风险，细分是战略还是紧迫 (纯时间维度)
            if (RiskEvaluator::isHighRisk(cpa, SAFE_RADIUS, CRITICAL_TCPA)) {
                currentState = SystemState::VO_AVOIDING;
            } else {
                currentState = SystemState::AGA_AVOIDING;
            }
        }
    }

    // ====================================================
    // STEP 3: 执行当前状态并输出指令
    // ====================================================
    if (currentState == SystemState::VO_AVOIDING) {
        // 紧急情况：过交规 -> 算 VO -> 直接执行
        ColregsDecision rule = Colregs::evaluate(own, target);
        cmd.targetHeading = VoPlanner::planSafeHeading(own, target, rule.action, SAFE_RADIUS);
        cmd.message = "[STATUS] HIGH RISK: Executing VO Emergency Evasion.";
    } 
    else if (currentState == SystemState::AGA_AVOIDING) {
        // 如果路径是空的，调一次交规，生成一次路径存起来
        if (activeAgaPath.empty()) {
            ColregsDecision rule = Colregs::evaluate(own, target);
            // 如果规则建议右转，K=1；如果是左转或直行（兜底），K=-1
            int K = (rule.action == AvoidanceAction::TURN_RIGHT) ? 1 : -1;
            activeAgaPath = AgaPlanner::planPath(own, target, K, ownRoute);
        }
        
        // 循迹：向着路径的第一个点开
        if (!activeAgaPath.empty()) {
            Position currentTarget = activeAgaPath.front();
            
            // 如果离当前目标点小于 50 米，且后面还有点，就扔掉当前点，走向下一个
            double dx = currentTarget.x - own.x;
            double dy = currentTarget.y - own.y;
            if (std::sqrt(dx * dx + dy * dy) < 50.0 && activeAgaPath.size() > 1) {
                activeAgaPath.erase(activeAgaPath.begin());
                currentTarget = activeAgaPath.front();
            }
            
            cmd.targetHeading = calculateHeadingToWaypoint(own, currentTarget);
            cmd.path = activeAgaPath; 
        }
        
        cmd.message = "[STATUS] Strategic Risk: Tracking AGA Trajectory.";
    }
    else {
        // 正常状态：进行优雅的导航复航！
        if (ownRoute.isFinished()) {
            cmd.targetHeading = own.heading; // 走完所有航线了，保持最后姿态
            cmd.targetSpeed = 0.0;           // 停船
            cmd.message = "[STATUS] Arrived at Final Destination.";
        } else {
            Position nextWp = ownRoute.getCurrentWaypoint();
            cmd.targetHeading = calculateHeadingToWaypoint(own, nextWp);
            cmd.message = "[STATUS] Normal Navigation. Tracking Waypoint " + std::to_string(ownRoute.currentIndex);
        }
    }

    return cmd;
}

// 1. 新增导航数学函数
double AvoidanceSystem::calculateHeadingToWaypoint(const ShipState& own, const Position& target) {
    double dx = target.x - own.x;
    double dy = target.y - own.y;
    
    // 航海方位角公式：atan2(dx, dy) 算出的是正北顺时针弧度
    double rad = std::atan2(dx, dy); 
    double deg = rad * 180.0 / M_PI;
    
    // 保证角度在 0~360 之间
    if (deg < 0) deg += 360.0;
    return deg;
}

// 2. 新增航路点到达判定 (假设到达半径为 50 米)
void AvoidanceSystem::checkWaypointArrival(const ShipState& own, Route& route) {
    if (route.isFinished()) return;
    
    Position target = route.getCurrentWaypoint();
    double dx = target.x - own.x;
    double dy = target.y - own.y;
    double dist = std::sqrt(dx * dx + dy * dy);
    
    // 如果距离小于 50 米，认为已经到达，切向下一个航路点
    if (dist < 50.0) {
        route.currentIndex++;
    }
}

} // namespace nav