# 声明要求的最低 CMake 版本 (PPT 第 87 页使用的是 3.10)
cmake_minimum_required(VERSION 3.10)

# 定义项目名称
project(NavigationAvoidanceSystem)

# 设置 C++ 标准 (PPT 第 89-90 页使用的是 C++11，这里保持一致)
set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ==========================================
# 关键步骤：设置头文件搜索路径 (解决跨文件夹 include 报错)
# ==========================================
# 这行代码告诉编译器：以后找头文件，都把 src 目录当作起点
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/src)

# ==========================================
# 收集源文件并生成可执行文件
# ==========================================
# 目前我们先把 main 和刚刚聊过的 AisParser 放进来
# 以后每写好一个新的 .cpp 文件，就添加到这个列表里
add_executable(avoidance_system
    src/main.cpp
    src/io/AisParser.cpp
    src/math/Mercator.cpp
    src/evaluation/RiskEvaluator.cpp
    src/evaluation/Colregs.cpp
    src/planner/VoPlanner.cpp
    src/planner/AgaPlanner.cpp
    src/core/AvoidanceSystem.cpp
)