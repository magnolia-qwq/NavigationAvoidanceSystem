#include "math/Mercator.h"
#include <cmath>

namespace nav {

void Mercator::setOrigin(double originLon, double originLat) {
    m_originLon = originLon;
    m_originLat = originLat;
}

ShipState Mercator::convertToState(const AisData& aisData) const {
    ShipState state;
    state.mmsi = aisData.mmsi;
    state.timestamp = aisData.timestamp;
    state.heading = aisData.hdg; // 保留原始船首向度数，供 COLREGs 规则判断使用

    // 1. 经纬度转局部平面坐标 X, Y (单位：米)
    double dLon = aisData.lon - m_originLon;
    double dLat = aisData.lat - m_originLat;

    // 纬度缩放系数，由原点纬度决定
    double cosLat = std::cos(m_originLat * DEG_TO_RAD); 

    state.x = dLon * DEG_TO_RAD * EARTH_RADIUS * cosLat;
    state.y = dLat * DEG_TO_RAD * EARTH_RADIUS;

    // 2. 航速航向解算为 XY 速度分量 (单位：米/秒)
    double speedMs = aisData.sog * KNOTS_TO_MS;
    double cogRad = aisData.cog * DEG_TO_RAD;

    // 航海系统中，0度是正北(Y轴正向)，顺时针增加。
    // 因此 X(东) = sin(cog), Y(北) = cos(cog)
    state.vx = speedMs * std::sin(cogRad);
    state.vy = speedMs * std::cos(cogRad);

    return state;
}

} // namespace nav