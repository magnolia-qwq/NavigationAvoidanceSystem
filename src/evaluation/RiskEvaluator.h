#pragma once
#include "core/DataModels.h"

namespace nav {

struct CpaResult {
    double dcpa; 
    double tcpa; 
    bool isRisk; 
};

class RiskEvaluator {
public:
    // 计算两船的 CPA
    static CpaResult calculateCpa(const ShipState& own, const ShipState& target);

    // ==========================================
    // 纯基于 CPA 的业务判定接口
    // ==========================================
    
    // 判定 1：常规碰撞风险 (战略圈)
    static bool hasCollisionRisk(const CpaResult& cpa, double safeDcpa, double riskTcpa);

    // 判定 2：紧急碰撞风险 (紧迫局面)
    static bool isHighRisk(const CpaResult& cpa, double safeDcpa, double criticalTcpa);

    // 判定 3：目标是否安全通过 (用于退出 VO)
    static bool isTargetPassed(const CpaResult& cpa, double safeDcpa);
};

} // namespace nav