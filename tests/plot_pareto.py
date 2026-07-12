import pandas as pd
import matplotlib.pyplot as plt
import os

# 1. 读取 C++ 算出来的 CSV
df = pd.read_csv('./tests/pareto_data.csv')

# 2. 区分 Rank 1 (帕累托前沿) 和 被支配解
pareto_front = df[df['Rank'] == 1]
dominated = df[df['Rank'] > 1]

# 3. 开始画图
plt.figure(figsize=(10, 6))

# 画被支配的劣质解 (灰色小点)
plt.scatter(dominated['F1_Economy'], dominated['F2_Safety'], 
            c='lightgray', alpha=0.5, label='Dominated Solutions (Rank > 1)')

# 画帕累托前沿 (红色大点)
scatter = plt.scatter(pareto_front['F1_Economy'], pareto_front['F2_Safety'], 
            c=pareto_front['Theta_Avoid'], cmap='viridis', 
            s=50, edgecolors='black', label='Pareto Front (Rank = 1)')

# 添加颜色条 (显示避让角度与解的关系)
cbar = plt.colorbar(scatter)
cbar.set_label('Avoidance Angle (Degrees)')

plt.xlabel('F1: Economy (Total Time in Mins) -> Minimize')
plt.ylabel('F2: Safety (-DCPA in Meters) -> Minimize')
plt.title('AGA Pareto Front Optimization (C++ Core)')
plt.legend()
plt.grid(True, linestyle='--', alpha=0.6)

plt.show()