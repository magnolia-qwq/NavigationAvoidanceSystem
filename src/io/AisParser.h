#pragma once
#include <string>
#include <vector>
#include "core/DataModels.h"

namespace nav {

class AisParser {
public:
    // 解析单行文本数据，将其转化为 AisData 结构体
    static AisData parseLine(const std::string& line);

    // 批量解析函数，用于在测试时一次性读取整个文件的所有行
    static std::vector<AisData> parseBatch(const std::vector<std::string>& lines);
};

} // namespace nav