#pragma once
#include "core/DataModels.h"
#include "evaluation/Colregs.h"

namespace nav {

class VoPlanner {
public:
    // VO 算法主接口：输入两船状态、当前指令和安全半径，输出安全的避让航向 (度)
    static double planSafeHeading(const ShipState& own, 
                                  const ShipState& target, 
                                  AvoidanceAction action, 
                                  double safeRadius);

private:
    // 核心判定：极其高效的无三角函数 VO 碰撞检测 (老师推荐的代数思想)
    static bool isInsideVO(const ShipState& own, const ShipState& target, 
                           double candVx, double candVy, double safeRadius);
};

} // namespace nav