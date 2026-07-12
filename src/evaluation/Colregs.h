#pragma once
#include "core/DataModels.h"

namespace nav {

// 避让动作枚举 (严格对应你的 -1, 0, 1)
enum class AvoidanceAction {
    TURN_LEFT = -1,
    STAND_ON = 0,    // 直行 / 保持航向
    TURN_RIGHT = 1
};

// 会遇局面类型 (仅用于系统内部记录和调试打印)
enum class EncounterSituation {
    SAFE_OR_FAR,        // 安全或距离太远
    HEAD_ON,            // 对遇
    WE_OVERTAKE,        // 本船追越他船
    STARBOARD_CROSSING, // 右舷交叉
    PORT_CROSSING,      // 左舷交叉
    TARGET_OVERTAKES    // 他船追越本船
};

// 评估结果封装
struct ColregsDecision {
    EncounterSituation situation;
    AvoidanceAction action;
};

class Colregs {
public:
    // 根据两船状态，评估会遇局面并输出避碰动作
    static ColregsDecision evaluate(const ShipState& own, const ShipState& target);

private:
    // 辅助函数：将任意角度归一化到 [0, 360) 范围内
    static double normalizeAngle(double angle);
    
    // 辅助函数：计算二维向量的模长（航速）
    static double calculateSpeed(double vx, double vy);
};

} // namespace nav