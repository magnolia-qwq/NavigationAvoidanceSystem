import matplotlib.pyplot as plt

# ==========================================
# 1. 把 C++ 控制台打印出来的数据粘贴到这里替换：
# ==========================================
own_start = (0.0, 0.0)
target_start = (0, 8000)
target_v =  (0, -15)
aga_path = [(0, 688.277), (1116.93, 3096.95), (0, 3432.97), (0, 5000)] # 这里替换为你复制出来的坐标列表

# ==========================================
# 2. 绘图逻辑
# ==========================================
fig, ax = plt.subplots(figsize=(10, 8))

# 画本船起点 (蓝色)
ax.plot(own_start[0], own_start[1], 'bo', markersize=8, label='Own Ship Start')

# 画目标船起点 (红色) 和速度向量
ax.plot(target_start[0], target_start[1], 'ro', markersize=8, label='Target Ship Start')
ax.arrow(target_start[0], target_start[1], 
         target_v[0] * 100, target_v[1] * 100, # 放大速度向量以便观察方向
         head_width=150, head_length=200, fc='r', ec='r', label='Target Velocity')

# 画 AGA 生成的折线路径 (绿色虚线)
if aga_path:
    # 将本船起点加入路径作为第 0 个点
    path_x = [own_start[0]] + [p[0] for p in aga_path]
    path_y = [own_start[1]] + [p[1] for p in aga_path]
    ax.plot(path_x, path_y, 'g--X', linewidth=2, markersize=8, label='AGA Path (pA, pB, pC, Waypoint)')

    # 给路径点打上标签
    labels = ['Start', 'Node A', 'Node B', 'Node C', 'Waypoint']
    for i, (x, y) in enumerate(zip(path_x, path_y)):
        if i < len(labels):
            ax.annotate(labels[i], (x, y), textcoords="offset points", xytext=(10,10), ha='center')

# 图表设置
ax.set_aspect('equal')
ax.grid(True, linestyle=':', alpha=0.7)
ax.legend()
plt.title('MASS Avoidance System - AGA Path Visualization')
plt.xlabel('X (meters)')
plt.ylabel('Y (meters)')

# 画一个 1000 米的安全圈在目标船身上做参考
safe_circle = plt.Circle(target_start, 1000.0, color='r', fill=False, linestyle='--', alpha=0.5, label='Safe Radius (1000m)')
ax.add_patch(safe_circle)

plt.show()