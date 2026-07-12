#include "planner/AgaPlanner.h"
#include "evaluation/RiskEvaluator.h"
#include <cmath>
#include <algorithm>
#include <limits>
#include <random>

namespace nav {

constexpr double PI = 3.14159265358979323846;
constexpr double DEG_TO_RAD = PI / 180.0;

FitnessScore AgaPlanner::evaluateFitness(const AgaGene& gene, 
                                         const ShipState& ownInit, 
                                         const ShipState& targetInit, 
                                         int K, 
                                         double safeRadius) 
{
    // 1. 衍生参数计算 (统一转换为 秒，以匹配 Vx, Vy 的 米/秒 单位)
    double t_straight_sec = gene.t_straight * 60.0;
    double t_avoid_sec = gene.t_avoid * 60.0;
    
    // 根据正弦定理推导复航时间 (加入防除零保护)
    double sinAvoid = std::sin(gene.theta_avoid * DEG_TO_RAD);
    double sinReturn = std::sin(gene.theta_return * DEG_TO_RAD);
    double t_return_sec = 0.0;
    if (std::abs(sinReturn) > 1e-6) {
        t_return_sec = t_avoid_sec * (std::abs(sinAvoid) / std::abs(sinReturn));
    } else {
        t_return_sec = t_avoid_sec; // 极端兜底
    }

    // 各阶段航向角
    double avoid_course = ownInit.heading + K * gene.theta_avoid;
    double return_course = ownInit.heading - K * gene.theta_return;

    // ==========================================
    // 节点 A (直航结束，开始避让)
    // ==========================================
    ShipState os_A = ownInit;
    ShipState ts_A = targetInit;
    
    // 直接用物理公式平移坐标 (告别复杂的经纬度！)
    os_A.x += os_A.vx * t_straight_sec;
    os_A.y += os_A.vy * t_straight_sec;
    ts_A.x += ts_A.vx * t_straight_sec;
    ts_A.y += ts_A.vy * t_straight_sec;
    
    // 更新 A 点后的本船速度向量 (变向不变速)
    double ownSpeed = std::sqrt(os_A.vx * os_A.vx + os_A.vy * os_A.vy);
    os_A.heading = avoid_course;
    os_A.vx = ownSpeed * std::sin(avoid_course * DEG_TO_RAD);
    os_A.vy = ownSpeed * std::cos(avoid_course * DEG_TO_RAD);

    // ==========================================
    // 节点 B (避让结束，开始复航)
    // ==========================================
    ShipState os_B = os_A;
    ShipState ts_B = ts_A;
    
    os_B.x += os_B.vx * t_avoid_sec;
    os_B.y += os_B.vy * t_avoid_sec;
    ts_B.x += ts_B.vx * t_avoid_sec;
    ts_B.y += ts_B.vy * t_avoid_sec;

    os_B.heading = return_course;
    os_B.vx = ownSpeed * std::sin(return_course * DEG_TO_RAD);
    os_B.vy = ownSpeed * std::cos(return_course * DEG_TO_RAD);

    // ==========================================
    // 节点 C (复航结束，恢复初始航向)
    // ==========================================
    ShipState os_C = os_B;
    ShipState ts_C = ts_B;

    os_C.x += os_C.vx * t_return_sec;
    os_C.y += os_C.vy * t_return_sec;
    ts_C.x += ts_C.vx * t_return_sec;
    ts_C.y += ts_C.vy * t_return_sec;

    os_C.heading = ownInit.heading;
    os_C.vx = ownInit.vx;
    os_C.vy = ownInit.vy;

    // ==========================================
    // 目标计算：经济性 f1 与 安全性 f2
    // ==========================================
    FitnessScore score;
    
    // f1: 总耗时 (分钟)
    score.f1_economy = gene.t_straight + gene.t_avoid + (t_return_sec / 60.0);

    // f2: 安全性计算 (调用之前的 CPA 算法)
    CpaResult cpa_A = RiskEvaluator::calculateCpa(os_A, ts_A);
    CpaResult cpa_B = RiskEvaluator::calculateCpa(os_B, ts_B);
    CpaResult cpa_C = RiskEvaluator::calculateCpa(os_C, ts_C);

    // CPA 是假设两条直线一直开下去的距离。但我们的每个阶段只有有限时间。
    // 如果算出来的 TCPA 发生在当前航段的时间之外，说明在这个航段内最危险的点其实是航段的终点！
    double eff_A = (cpa_A.tcpa < 0 || cpa_A.tcpa > t_avoid_sec) ? safeRadius : cpa_A.dcpa;
    double eff_B = (cpa_B.tcpa < 0 || cpa_B.tcpa > t_return_sec) ? safeRadius : cpa_B.dcpa;
    // C点是恢复直航后无限开下去，所以正常取 DCPA
    double eff_C = (cpa_C.tcpa < 0) ? safeRadius : cpa_C.dcpa;

    double min_actual_dcpa = std::min({eff_A, eff_B, eff_C});
    
    // 取负数，将求最大安全距离转化为求极小值优化问题
    score.f2_safety = -min_actual_dcpa;

    return score;
}

// 判断 A 是否支配 B (双目标最小化问题)
bool AgaPlanner::dominates(const Individual& a, const Individual& b) {
    bool betterInAtLeastOne = false;
    bool notWorseInAll = true;

    // 检查 f1_economy
    if (a.score.f1_economy > b.score.f1_economy) notWorseInAll = false;
    else if (a.score.f1_economy < b.score.f1_economy) betterInAtLeastOne = true;

    // 检查 f2_safety
    if (a.score.f2_safety > b.score.f2_safety) notWorseInAll = false;
    else if (a.score.f2_safety < b.score.f2_safety) betterInAtLeastOne = true;

    return notWorseInAll && betterInAtLeastOne;
}

// NSGA-II 核心算法：快速非支配排序
void AgaPlanner::fastNonDominatedSort(std::vector<Individual>& population) {
    int popSize = population.size();
    
    // S[i] 存储被个体 i 支配的个体索引列表
    std::vector<std::vector<int>> S(popSize);
    // n[i] 存储支配个体 i 的个体数量
    std::vector<int> n(popSize, 0);
    
    // fronts 存储按 Rank 划分的个体集合 (存指针为了方便修改)
    std::vector<std::vector<Individual*>> fronts;
    fronts.push_back(std::vector<Individual*>()); // 初始化第 0 层 (Rank 1)

    // 第一步：找出所有 Rank 1 的个体
    for (int p = 0; p < popSize; ++p) {
        for (int q = 0; q < popSize; ++q) {
            if (p == q) continue;
            if (dominates(population[p], population[q])) {
                S[p].push_back(q); // p 支配 q
            } else if (dominates(population[q], population[p])) {
                n[p]++;            // q 支配 p
            }
        }
        if (n[p] == 0) {
            population[p].rank = 1; // 没有任何人支配它，它就是最牛的 Rank 1
            fronts[0].push_back(&population[p]);
        }
    }

    // 第二步：逐层剥离，找出 Rank 2, Rank 3...
    int frontIndex = 0;
    while (!fronts[frontIndex].empty()) {
        std::vector<Individual*> nextFront;
        for (Individual* p : fronts[frontIndex]) {
            // p 属于当前前沿，遍历所有被 p 支配的个体 q
            // 因为 p 要被移除了，所以 q 的被支配数减 1
            int pIndex = p - &population[0]; // 利用指针运算获取原数组索引
            for (int qIndex : S[pIndex]) {
                n[qIndex]--;
                if (n[qIndex] == 0) {
                    population[qIndex].rank = frontIndex + 2; // +1 因为 index 从 0 开始，再 +1 进下一层
                    nextFront.push_back(&population[qIndex]);
                }
            }
        }
        frontIndex++;
        if (!nextFront.empty()) {
            fronts.push_back(nextFront);
        } else {
            break; // 找完了
        }
    }

    // 第三步：计算每层的拥挤度距离
    for (auto& front : fronts) {
        calculateCrowdingDistance(front);
    }
}

// NSGA-II 拥挤度计算：保证分布均匀
void AgaPlanner::calculateCrowdingDistance(std::vector<Individual*>& front) {
    int size = front.size();
    if (size == 0) return;
    
    for (Individual* ind : front) ind->crowdingDistance = 0.0;
    if (size <= 2) {
        for (Individual* ind : front) ind->crowdingDistance = std::numeric_limits<double>::infinity();
        return;
    }

    // 针对 f1_economy 排序并计算拥挤度
    std::sort(front.begin(), front.end(), [](const Individual* a, const Individual* b) {
        return a->score.f1_economy < b->score.f1_economy;
    });
    front[0]->crowdingDistance = std::numeric_limits<double>::infinity();
    front[size - 1]->crowdingDistance = std::numeric_limits<double>::infinity();
    
    double f1_min = front[0]->score.f1_economy;
    double f1_max = front[size - 1]->score.f1_economy;
    if (f1_max - f1_min > 1e-6) {
        for (int i = 1; i < size - 1; ++i) {
            front[i]->crowdingDistance += (front[i+1]->score.f1_economy - front[i-1]->score.f1_economy) / (f1_max - f1_min);
        }
    }

    // 针对 f2_safety 排序并计算拥挤度
    std::sort(front.begin(), front.end(), [](const Individual* a, const Individual* b) {
        return a->score.f2_safety < b->score.f2_safety;
    });
    front[0]->crowdingDistance = std::numeric_limits<double>::infinity();
    front[size - 1]->crowdingDistance = std::numeric_limits<double>::infinity();
    
    double f2_min = front[0]->score.f2_safety;
    double f2_max = front[size - 1]->score.f2_safety;
    if (f2_max - f2_min > 1e-6) {
        for (int i = 1; i < size - 1; ++i) {
            if (front[i]->crowdingDistance != std::numeric_limits<double>::infinity()) {
                front[i]->crowdingDistance += (front[i+1]->score.f2_safety - front[i-1]->score.f2_safety) / (f2_max - f2_min);
            }
        }
    }
}

// 1. 辅助函数：边界限制
double AgaPlanner::clamp(double value, double minVal, double maxVal) {
    return std::max(minVal, std::min(value, maxVal));
}

// 2. 二元锦标赛选择 (严格基于你算出的 rank 和 crowdingDistance)
Individual AgaPlanner::tournamentSelection(const std::vector<Individual>& pop) {
    static std::random_device rd;
    static std::mt19937 gen(rd());
    std::uniform_int_distribution<> dist(0, pop.size() - 1);

    int idx1 = dist(gen);
    int idx2 = dist(gen);
    const Individual& p1 = pop[idx1];
    const Individual& p2 = pop[idx2];

    // Rank 越小越好 (Rank 1 是最强前沿)
    if (p1.rank < p2.rank) return p1;
    if (p2.rank < p1.rank) return p2;

    // Rank 相同时，拥挤度越大越好 (保持解的多样性)
    if (p1.crowdingDistance > p2.crowdingDistance) return p1;
    return p2;
}

// 3. 算术交叉 (Arithmetic Crossover)
void AgaPlanner::crossover(const Individual& parent1, const Individual& parent2, Individual& child1, Individual& child2) {
    static std::random_device rd;
    static std::mt19937 gen(rd());
    std::uniform_real_distribution<> dist(0.0, 1.0);

    // 设定交叉概率 0.8
    if (dist(gen) > 0.8) {
        child1 = parent1;
        child2 = parent2;
        return;
    }

    double alpha = dist(gen);
    
    child1.gene.t_straight = alpha * parent1.gene.t_straight + (1 - alpha) * parent2.gene.t_straight;
    child1.gene.t_avoid = alpha * parent1.gene.t_avoid + (1 - alpha) * parent2.gene.t_avoid;
    child1.gene.theta_avoid = alpha * parent1.gene.theta_avoid + (1 - alpha) * parent2.gene.theta_avoid;
    child1.gene.theta_return = alpha * parent1.gene.theta_return + (1 - alpha) * parent2.gene.theta_return;

    child2.gene.t_straight = (1 - alpha) * parent1.gene.t_straight + alpha * parent2.gene.t_straight;
    child2.gene.t_avoid = (1 - alpha) * parent1.gene.t_avoid + alpha * parent2.gene.t_avoid;
    child2.gene.theta_avoid = (1 - alpha) * parent1.gene.theta_avoid + alpha * parent2.gene.theta_avoid;
    child2.gene.theta_return = (1 - alpha) * parent1.gene.theta_return + alpha * parent2.gene.theta_return;
}

// 4. 高斯变异 (Mutation)
void AgaPlanner::mutate(Individual& ind) {
    static std::random_device rd;
    static std::mt19937 gen(rd());
    std::uniform_real_distribution<> prob(0.0, 1.0);
    std::normal_distribution<> gauss(0.0, 1.0); // 标准正态分布

    double mutationRate = 0.1; // 基因突变率

    if (prob(gen) < mutationRate) ind.gene.t_straight += gauss(gen) * 0.5;
    if (prob(gen) < mutationRate) ind.gene.t_avoid += gauss(gen) * 1.5;
    if (prob(gen) < mutationRate) ind.gene.theta_avoid += gauss(gen) * 5.0;
    if (prob(gen) < mutationRate) ind.gene.theta_return += gauss(gen) * 5.0;

    // 必须限制基因在物理范围内，防止算出反向开船的离谱数据
    ind.gene.t_straight = clamp(ind.gene.t_straight, 0.0, 3.0);
    ind.gene.t_avoid = clamp(ind.gene.t_avoid, 2.0, 15.0);
    ind.gene.theta_avoid = clamp(ind.gene.theta_avoid, 5.0, 90.0);
    ind.gene.theta_return = clamp(ind.gene.theta_return, 5.0, 90.0);
}

// ======================================================================
// 真正的 NSGA-II 规划主函数 (包含完整的进化迭代)
// ======================================================================
std::vector<Position> AgaPlanner::planPath(const ShipState& ownInit, 
                                           const ShipState& targetInit, 
                                           int K, 
                                           const Route& currentRoute) 
{
    int popSize = 100;        // 种群大小
    int maxGenerations = 50; // 进化代数
    double safeRadius = 1000.0; // 安全半径阈值

    std::vector<Individual> population(popSize);
    
    // 1. 初始化初代种群
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> d_t_straight(0.0, 2.0);   
    std::uniform_real_distribution<> d_t_avoid(3.0, 8.0);     
    std::uniform_real_distribution<> d_theta_avoid(10.0, 60.0); 
    std::uniform_real_distribution<> d_theta_return(10.0, 60.0); 

    for (int i = 0; i < popSize; ++i) {
        population[i].gene.t_straight = d_t_straight(gen);
        population[i].gene.t_avoid = d_t_avoid(gen);
        population[i].gene.theta_avoid = d_theta_avoid(gen);
        population[i].gene.theta_return = d_theta_return(gen);
        population[i].score = evaluateFitness(population[i].gene, ownInit, targetInit, K, safeRadius);
    }

    // 2. 核心进化循环 (Evolution Loop)
    for (int genIdx = 0; genIdx < maxGenerations; ++genIdx) {
        
        // 步骤 A: 对当前种群进行非支配排序和拥挤度计算
        fastNonDominatedSort(population); 

        // 步骤 B: 生成子代种群 (Offspring)
        std::vector<Individual> offspring(popSize);
        for (int i = 0; i < popSize; i += 2) {
            Individual p1 = tournamentSelection(population);
            Individual p2 = tournamentSelection(population);
            crossover(p1, p2, offspring[i], offspring[i+1]);
            mutate(offspring[i]);
            mutate(offspring[i+1]);
            
            // 评估子代适应度
            offspring[i].score = evaluateFitness(offspring[i].gene, ownInit, targetInit, K, safeRadius);
            offspring[i+1].score = evaluateFitness(offspring[i+1].gene, ownInit, targetInit, K, safeRadius);
        }

        // 步骤 C: NSGA-II 精英保留策略 (Elitism) - 合并父代和子代 (大小为 2N)
        std::vector<Individual> combined = population;
        combined.insert(combined.end(), offspring.begin(), offspring.end());

        // 对 2N 的庞大混合种群重新进行非支配排序
        fastNonDominatedSort(combined);

        // 步骤 D: 优胜劣汰，只挑取前 N 个最强基因进入下一代
        // 排序规则：Rank 小的优先；Rank 相同的，Crowding Distance 大的优先
        std::sort(combined.begin(), combined.end(), [](const Individual& a, const Individual& b) {
            if (a.rank != b.rank) return a.rank < b.rank;
            return a.crowdingDistance > b.crowdingDistance;
        });

        // 截断保留前 N 个
        population.assign(combined.begin(), combined.begin() + popSize);
    }

    // 3. 进化结束，提取最终的最强王者
    Individual bestInd = population[0];
    bool foundSafe = false;

    // 遍历所有 Rank 1 的个体，寻找既满足绝对安全 (DCPA >= safeRadius) 又最经济的解
    for (const auto& ind : population) {
        if (ind.rank > 1) break; // 已经按 Rank 排好序了，遇到 Rank 2 直接退出循环

        // 我们的 f2_safety 存的是 -DCPA。
        // 绝对安全意味着 DCPA >= safeRadius，即 f2_safety <= -safeRadius
        if (ind.score.f2_safety <= -safeRadius) {
            if (!foundSafe) {
                bestInd = ind;
                foundSafe = true;
            } else {
                // 在所有满足安全底线的解里，挑一个耗时 (f1_economy) 最短的！
                if (ind.score.f1_economy < bestInd.score.f1_economy) {
                    bestInd = ind;
                }
            }
        }
    }

    // 兜底逻辑：如果目标船太变态，没能找到一个绝对安全的解 (都小于 safeRadius)
    if (!foundSafe) {
        // 那就在 Rank 1 里挑一个 f2_safety 最小 (DCPA 最大、相对最安全) 的解
        // 哪怕知道接下来必定会进 VO，也要尽可能让 VO 晚点触发，减轻 VO 的压力
        for (const auto& ind : population) {
            if (ind.rank > 1) break;
            if (ind.score.f2_safety < bestInd.score.f2_safety) {
                bestInd = ind;
            }
        }
    }

    const AgaGene& bestGene = bestInd.gene;

    // 4. 将最强基因解码为物理坐标系下的轨迹 Path (代码与上一版完全一致)
    double t_straight_sec = bestGene.t_straight * 60.0;
    double t_avoid_sec = bestGene.t_avoid * 60.0;
    
    double sinAvoid = std::sin(bestGene.theta_avoid * DEG_TO_RAD);
    double sinReturn = std::sin(bestGene.theta_return * DEG_TO_RAD);
    double t_return_sec = 0.0;
    if (std::abs(sinReturn) > 1e-6) {
        t_return_sec = t_avoid_sec * (std::abs(sinAvoid) / std::abs(sinReturn));
    } else {
        t_return_sec = t_avoid_sec;
    }

    double avoid_course = ownInit.heading + K * bestGene.theta_avoid;
    double return_course = ownInit.heading - K * bestGene.theta_return;
    double ownSpeed = std::sqrt(ownInit.vx * ownInit.vx + ownInit.vy * ownInit.vy);

    std::vector<Position> path;

    Position pA = { ownInit.x + ownInit.vx * t_straight_sec, ownInit.y + ownInit.vy * t_straight_sec };
    path.push_back(pA);

    Position pB = { pA.x + ownSpeed * std::sin(avoid_course * DEG_TO_RAD) * t_avoid_sec, 
                    pA.y + ownSpeed * std::cos(avoid_course * DEG_TO_RAD) * t_avoid_sec };
    path.push_back(pB);

    Position pC = { pB.x + ownSpeed * std::sin(return_course * DEG_TO_RAD) * t_return_sec, 
                    pB.y + ownSpeed * std::cos(return_course * DEG_TO_RAD) * t_return_sec };
    path.push_back(pC);

    if (!currentRoute.isFinished()) {
        path.push_back(currentRoute.getCurrentWaypoint());
    }

    return path;
}

} // namespace nav