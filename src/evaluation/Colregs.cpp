#include "evaluation/Colregs.h"
#include <cmath>

namespace nav {

// 常量定义
constexpr double PI = 3.14159265358979323846;
constexpr double RAD_TO_DEG = 180.0 / PI;

double Colregs::normalizeAngle(double angle) {
    while (angle < 0.0) angle += 360.0;
    while (angle >= 360.0) angle -= 360.0;
    return angle;
}

double Colregs::calculateSpeed(double vx, double vy) {
    return std::sqrt(vx * vx + vy * vy);
}

ColregsDecision Colregs::evaluate(const ShipState& own, const ShipState& target) {
    ColregsDecision decision = {EncounterSituation::SAFE_OR_FAR, AvoidanceAction::STAND_ON};

    // 1. 计算目标真方位 (True Bearing)
    double dx = target.x - own.x;
    double dy = target.y - own.y;
    // 航海方位角：北为0，东为90 -> atan2(x, y)
    double trueBearing = normalizeAngle(std::atan2(dx, dy) * RAD_TO_DEG);

    // 2. 计算本船视角的舷角 (Relative Bearing, 0~360)
    double Q = normalizeAngle(trueBearing - own.heading);

    // 3. 计算航向交叉角
    double C = normalizeAngle(target.heading - own.heading);

    // 4. 计算目标船视角的舷角 (用于判断我们是否在追越它)
    double trueBearingToOwn = normalizeAngle(trueBearing + 180.0);
    double QT = normalizeAngle(trueBearingToOwn - target.heading);

    // 计算两船绝对航速
    double vOwn = calculateSpeed(own.vx, own.vy);
    double vTarget = calculateSpeed(target.vx, target.vy);

    // ==========================================
    // 核心决策树 (严格按照 COLREGs 逻辑与优先级)
    // ==========================================

    // 优先判断：本船追越他船 (Rule 13)
    // 条件：我们在他船正横后大于 22.5 度 (112.5 ~ 247.5)，且速度更快
    if (QT >= 112.5 && QT <= 247.5 && vOwn > vTarget) {
        decision.situation = EncounterSituation::WE_OVERTAKE;
        // 指标一判断：目标偏右，我们往左躲 (-1)；目标偏左，我们往右躲 (1)
        if (Q >= 0.0 && Q <= 90.0) {
            decision.action = AvoidanceAction::TURN_LEFT;
        } else {
            decision.action = AvoidanceAction::TURN_RIGHT;
        }
        return decision;
    }

    // 判断：他船追越本船 (Rule 13)
    // 条件：他船在我们正横后大于 22.5 度
    if (Q >= 112.5 && Q <= 247.5) {
        decision.situation = EncounterSituation::TARGET_OVERTAKES;
        decision.action = AvoidanceAction::STAND_ON; // 我们是直航船
        return decision;
    }

    // 判断：对遇局面 (Rule 14)
    // 条件：目标在正前方 5 度以内，且航向近乎相反 (180 +- 5度)
    bool isFront = (Q >= 355.0 || Q <= 5.0);
    bool isOpposite = (C >= 175.0 && C <= 185.0);
    if (isFront && isOpposite) {
        decision.situation = EncounterSituation::HEAD_ON;
        decision.action = AvoidanceAction::TURN_RIGHT; // 各自向右转向
        return decision;
    }

    // 判断：右舷交叉 (Rule 15)
    // 条件：只要目标在右侧 (0 ~ 112.5)，且没被上面的对遇拦截，统统算右舷交叉
    if (Q >= 0.0 && Q <= 112.5) {
        decision.situation = EncounterSituation::STARBOARD_CROSSING;
        decision.action = AvoidanceAction::TURN_RIGHT; 
        return decision;
    }

    // 判断：左舷交叉 (Rule 15 & 17)
    // 条件：只要目标在左侧 (247.5 ~ 360)，且没被上面的对遇拦截，统统算左舷交叉
    if (Q >= 247.5 && Q <= 360.0) {
        decision.situation = EncounterSituation::PORT_CROSSING;
        decision.action = AvoidanceAction::STAND_ON; 
        return decision;
    }
    return decision;
}

} // namespace nav