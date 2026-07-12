#include "io/AisParser.h"
#include <sstream>
#include <iostream>

namespace nav {

AisData AisParser::parseLine(const std::string& line) {
    AisData data = {}; // 初始化为空
    std::stringstream ss(line);
    std::string item;
    std::vector<std::string> tokens;

    // 1. 切割字符串
    while (std::getline(ss, item, ',')) {
        tokens.push_back(item);
    }

    // 2. 字段映射与类型转换
    // 确保数据完整性，必须至少有 11 个字段
    if (tokens.size() >= 11) {
        try {
            // 我们只提取保留的 7 个字段
            data.mmsi = std::stoul(tokens[0]);
            data.sog = std::stod(tokens[2]);
            data.lon = std::stod(tokens[3]);
            data.lat = std::stod(tokens[4]);
            data.cog = std::stod(tokens[5]);
            data.hdg = std::stod(tokens[6]);
            data.timestamp = std::stoull(tokens[10]);
        } catch (const std::exception& e) {
            // 如果遇到乱码或无法转换的数字，捕获异常防止程序崩溃
            std::cerr << "AIS 解析类型转换错误: " << e.what() << " 原始数据: " << line << std::endl;
        }
    } else {
        std::cerr << "AIS 数据字段不足 11 个，丢弃该行: " << line << std::endl;
    }

    return data;
}

std::vector<AisData> AisParser::parseBatch(const std::vector<std::string>& lines) {
    std::vector<AisData> result;
    result.reserve(lines.size()); // 提前分配内存，提高效率
    
    for (const auto& line : lines) {
        // 如果是空行或者表头，可以跳过
        if (line.empty() || line.find("mmsi") != std::string::npos) {
            continue;
        }
        result.push_back(parseLine(line));
    }
    return result;
}

}