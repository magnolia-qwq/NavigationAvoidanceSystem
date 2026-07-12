#include "evaluation/RiskEvaluator.h"
#include <cmath>

namespace nav {

CpaResult RiskEvaluator::calculateCpa(const ShipState& own, const ShipState& target) {
    CpaResult result = {0.0, 0.0, false};

    double dx = target.x - own.x;
    double dy = target.y - own.y;
    double dvx = target.vx - own.vx;
    double dvy = target.vy - own.vy;
    double vRelSq = dvx * dvx + dvy * dvy;

    if (vRelSq < 1e-6) {
        result.tcpa = 0.0;
        result.dcpa = std::sqrt(dx * dx + dy * dy);
        return result;
    }

    result.tcpa = -(dx * dvx + dy * dvy) / vRelSq;
    
    // 精华所在：如果会遇点在过去，当下的 DCPA 就是两船的真实物理距离
    if (result.tcpa < 0) {
        result.dcpa = std::sqrt(dx * dx + dy * dy); 
    } else {
        double cx = dx + dvx * result.tcpa;
        double cy = dy + dvy * result.tcpa;
        result.dcpa = std::sqrt(cx * cx + cy * cy);
    }

    return result;
}

// 逻辑判定
bool RiskEvaluator::hasCollisionRisk(const CpaResult& cpa, double safeDcpa, double riskTcpa) {
    return (cpa.dcpa < safeDcpa) && (cpa.tcpa > 0) && (cpa.tcpa < riskTcpa);
}

bool RiskEvaluator::isHighRisk(const CpaResult& cpa, double safeDcpa, double criticalTcpa) {
    // 只有在真的会切入安全圈的前提下，时间不足才叫紧迫
    return (cpa.dcpa < safeDcpa) && (cpa.tcpa > 0) && (cpa.tcpa < criticalTcpa);
}

bool RiskEvaluator::isTargetPassed(const CpaResult& cpa, double safeDcpa) {
    // 目标在远离，并且拉开的距离（此时等同于 dcpa）已经大于安全半径
    return (cpa.tcpa < 0) && (cpa.dcpa > safeDcpa);
}

} // namespace nav