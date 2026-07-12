#include <iostream>
#include <vector>
#include <string>
#include <iomanip>

#include "core/DataModels.h"
#include "io/AisParser.h"
#include "math/Mercator.h"
#include "evaluation/Colregs.h"
#include "planner/VoPlanner.h" // 引入刚写好的 VO 算法

// ... (保留之前的 getActionString 和 getSituationString 辅助函数) ...
std::string getActionString(nav::AvoidanceAction action) {
    switch (action) {
        case nav::AvoidanceAction::TURN_LEFT:  return "-1 (Turn Left / 向左避让)";
        case nav::AvoidanceAction::STAND_ON:   return "0 (Stand On / 保持直行)";
        case nav::AvoidanceAction::TURN_RIGHT: return "1 (Turn Right / 向右避让)";
        default: return "Unknown";
    }
}
std::string getSituationString(nav::EncounterSituation sit) {
    switch (sit) {
        case nav::EncounterSituation::SAFE_OR_FAR:        return "Safe or Far (安全)";
        case nav::EncounterSituation::HEAD_ON:            return "Head-On (对遇)";
        case nav::EncounterSituation::WE_OVERTAKE:        return "We Overtake (本船追越他船)";
        case nav::EncounterSituation::STARBOARD_CROSSING: return "Starboard Crossing (右舷交叉)";
        case nav::EncounterSituation::PORT_CROSSING:      return "Port Crossing (左舷交叉)";
        case nav::EncounterSituation::TARGET_OVERTAKES:   return "Target Overtakes (他船追越本船)";
        default: return "Unknown";
    }
}

int main() {
    std::cout << "=== Navigation Avoidance System (VO Algorithm Test) ===" << std::endl;

    // 1. 数据解析与投影
    // 我们故意构造一个“右舷交叉”的危险局面，测试避让效果
    // 本船：航向 0度(正北)，航速 15节
    std::string rawOwnShip = "1,0,15.0,113.5000,21.5000,0.0,0,0,0,0,100";
    // 目标船：在我们的东北方，航向 270度(正西，即将横穿我们前方)，航速 10节
    std::string rawTargetShip = "2,0,10.0,113.5200,21.5200,270.0,270,0,0,0,100";

    nav::AisData ownAis = nav::AisParser::parseLine(rawOwnShip);
    nav::AisData targetAis = nav::AisParser::parseLine(rawTargetShip);

    nav::Mercator mercator;
    mercator.setOrigin(ownAis.lon, ownAis.lat); 
    nav::ShipState ownState = mercator.convertToState(ownAis);
    nav::ShipState targetState = mercator.convertToState(targetAis);

    // 2. 规则评估
    nav::ColregsDecision decision = nav::Colregs::evaluate(ownState, targetState);
    
    std::cout << "\n[COLREGs Evaluation]" << std::endl;
    std::cout << "Situation: " << getSituationString(decision.situation) << std::endl;
    std::cout << "Rule Action: " << getActionString(decision.action) << std::endl;

    // 3. 速度障碍法 (VO) 路径规划
    std::cout << "\n[VO Planner Execution]" << std::endl;
    std::cout << "Original Heading: " << ownState.heading << " deg" << std::endl;

    // 设置安全半径为 1000 米 (常数法)
    double safeRadius = 1000.0; 
    
    double safeHeading = nav::VoPlanner::planSafeHeading(ownState, targetState, decision.action, safeRadius);

    std::cout << "Safe Radius: " << safeRadius << " m" << std::endl;
    std::cout << ">> Recommended Safe Heading: " << safeHeading << " deg <<" << std::endl;
    
    double headingDiff = safeHeading - ownState.heading;
    std::cout << ">> Evasive Steering Required: " << headingDiff << " deg <<" << std::endl;

    return 0;
}