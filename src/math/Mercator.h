#pragma once
#include "core/DataModels.h"

namespace nav {

class Mercator {
public:
    // 初始化投影坐标系原点（通常传入本船起始经纬度）
    void setOrigin(double originLon, double originLat);

    // 将 AIS 数据转换为用于避碰计算的物理状态
    // 完成功能：经纬度 -> XY坐标；节/度 -> m/s 的 X/Y 速度分量
    ShipState convertToState(const AisData& aisData) const;

private:
    double m_originLon = 0.0;
    double m_originLat = 0.0;

    // 地球平均半径 (单位：米)
    static constexpr double EARTH_RADIUS = 6371000.0;
    // 节 (knots) 到 米/秒 (m/s) 的转换系数
    static constexpr double KNOTS_TO_MS = 0.514444;
    // 角度转弧度系数
    static constexpr double DEG_TO_RAD = 3.14159265358979323846 / 180.0;
};

}