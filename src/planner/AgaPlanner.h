#pragma once
#include "core/DataModels.h"
#include <vector>

namespace nav {

// 1. AGA 的基因编码
struct AgaGene {
    double t_straight;   // 直航时间 (分钟)
    double theta_avoid;  // 避让转向角度绝对值 (度)
    double t_avoid;      // 避让时间 (分钟)
    double theta_return; // 复航角度绝对值 (度)
};

// 2. 适应度得分
struct FitnessScore {
    double f1_economy;   // 经济性指标 (总耗时) - 越小越好
    double f2_safety;    // 安全性指标 (负的最小 DCPA) - 越小越好
};

// 3. 【新增】种群个体定义
struct Individual {
    AgaGene gene;
    FitnessScore score;
    int rank;                 // 帕累托等级 (Rank 1 为最优的前沿)
    double crowdingDistance;  // 拥挤度距离
};

class AgaPlanner {
public:
    static FitnessScore evaluateFitness(const AgaGene& gene, const ShipState& ownInit, const ShipState& targetInit, int K, double safeRadius);

    // 【新增】NSGA-II 核心：快速非支配排序与拥挤度计算
    static void fastNonDominatedSort(std::vector<Individual>& population);

    static std::vector<Position> planPath(const ShipState& ownInit, 
                                          const ShipState& targetInit, 
                                          int K, 
                                          const Route& currentRoute);
    
private:
    // 辅助函数：判断个体 A 是否支配个体 B
    static bool dominates(const Individual& a, const Individual& b);
    
    // 辅助函数：计算某一前沿层级的拥挤度
    static void calculateCrowdingDistance(std::vector<Individual*>& front);

    // ---------------- 新增：遗传操作算子 ----------------
    static Individual tournamentSelection(const std::vector<Individual>& population);
    static void crossover(const Individual& parent1, const Individual& parent2, Individual& child1, Individual& child2);
    static void mutate(Individual& ind);
    
    // 辅助函数：将基因限制在物理合理范围内
    static double clamp(double value, double minVal, double maxVal);

};

} // namespace nav