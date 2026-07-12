#include <iostream>
#include <fstream>
#include <vector>
#include <random>
#include <iomanip>

#include "core/DataModels.h"
#include "planner/AgaPlanner.h"

int main() {
    std::cout << "=== AGA Pareto Front Generator (C++ to CSV) ===" << std::endl;

    // 1. 初始化测试场景：本船与目标船构成危险交叉
    nav::ShipState ownInit = {1, 0, 0, 0, 15.0 * 0.514, 0.0};     // 原点，向北(Vy>0)，15节
    nav::ShipState targetInit = {2, 2000, 3000, -10.0 * 0.514, 0, 270.0}; // 右前侧，向西横穿，10节
    int K = 1; // 规则要求右转
    double safeRadius = 1000.0;

    // 2. 准备随机数生成器 (生成随机基因)
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> dist_t_straight(0.0, 5.0);   // 直航 0~5 分钟
    std::uniform_real_distribution<> dist_theta(10.0, 60.0);      // 转向 10~60 度
    std::uniform_real_distribution<> dist_t_avoid(5.0, 20.0);     // 避让 5~20 分钟

    // 3. 随机生成初始种群 (比如 1000 个随机航线)
    int POP_SIZE = 1000;
    std::vector<nav::Individual> population(POP_SIZE);

    for (int i = 0; i < POP_SIZE; ++i) {
        nav::AgaGene gene;
        gene.t_straight = dist_t_straight(gen);
        gene.theta_avoid = dist_theta(gen);
        gene.t_avoid = dist_t_avoid(gen);
        gene.theta_return = dist_theta(gen); // 简化处理，复航角度范围相同

        population[i].gene = gene;
        // 评估这个基因的得分
        population[i].score = nav::AgaPlanner::evaluateFitness(gene, ownInit, targetInit, K, safeRadius);
    }

    // 4. 执行 NSGA-II 核心：非支配排序
    std::cout << "Running Fast Non-Dominated Sort..." << std::endl;
    nav::AgaPlanner::fastNonDominatedSort(population);

    // 5. 导出数据到 CSV
    std::ofstream outFile("./tests/pareto_data.csv");
    outFile << "Rank,F1_Economy,F2_Safety,Theta_Avoid\n"; // 表头

    int rank1Count = 0;
    for (const auto& ind : population) {
        outFile << ind.rank << ","
                << ind.score.f1_economy << ","
                << ind.score.f2_safety << ","
                << ind.gene.theta_avoid << "\n";
        if (ind.rank == 1) rank1Count++;
    }
    outFile.close();

    std::cout << "Optimization done!" << std::endl;
    std::cout << "Found " << rank1Count << " Pareto optimal solutions (Rank 1)." << std::endl;
    std::cout << "Data exported to 'pareto_data.csv'" << std::endl;

    return 0;
}