#pragma once

#include <cmath>
#include <utility>
#include "mapInfo.h"

// On our robot the axle is forward and left of the receiver midpoint.
constexpr double VIVE_MIDPOINT_TO_AXLE_FORWARD_MM = 95.1;
constexpr double VIVE_MIDPOINT_TO_AXLE_LEFT_MM = 23.0;

// Four-corner planar homography, raw Vive -> unit field rectangle.
// TL (6680,2334), BL (5110,5131), BR (1246,5214), TR (1361,2827).
// Field +X is right, +Y is up. Raw telemetry stays raw; planner coordinates
// remain normalized 1000..8000. Coefficients are shared with map-config.js.
#if defined(TEAM12_SIMULATION) && TEAM12_SIMULATION
constexpr double VIVE_TO_UNIT[9] = {1.0/7000, 0, -1.0/7, 0, 1.0/7000, -1.0/7, 0, 0, 1};
constexpr double UNIT_TO_VIVE[9] = {7000, 0, 1000, 0, 7000, 1000, 0, 0, 1};
#else
constexpr double VIVE_TO_UNIT[9] = {
    -0.00015777861900212388, -0.00008856361524252217, 1.2606686529102342,
    -0.000007166590546518172, -0.0003336350105029672, 1.7485025165834327,
    0.000016325691604233827, -0.00008017568238968127, 1
};
constexpr double UNIT_TO_VIVE[9] = {
    -3719.7338004414314, -240.57626261515415, 5110,
    686.6949955845668, -3429.6175145125408, 5131,
    0.11578346674042327, -0.2710443506908914, 1
};
#endif

inline std::pair<double, double> projectVivePoint(const double *m, double x, double y) {
    const double w = m[6]*x + m[7]*y + m[8];
    if (!std::isfinite(w) || std::fabs(w) < 1e-12) return {NAN, NAN};
    return {(m[0]*x + m[1]*y + m[2])/w, (m[3]*x + m[4]*y + m[5])/w};
}
inline std::pair<double, double> viveToMap(double x, double y) {
    const auto p = projectVivePoint(VIVE_TO_UNIT, x, y);
    return {1000 + p.first*7000, 1000 + p.second*7000};
}
inline std::pair<double, double> viveToFieldMm(double x, double y) {
    const auto p = projectVivePoint(VIVE_TO_UNIT, x, y);
    return {p.first*MAP_FIELD_LENGTH_MM, p.second*MAP_FIELD_WIDTH_MM};
}
inline std::pair<int, int> mapToVive(int x, int y) {
    const auto p = projectVivePoint(UNIT_TO_VIVE, (x-1000.0)/7000, (y-1000.0)/7000);
    return {static_cast<int>(std::lround(p.first)), static_cast<int>(std::lround(p.second))};
}
// Transform both endpoints: a projective transform cannot map a free direction vector.
inline double viveFieldHeading(double fromX, double fromY, double toX, double toY) {
    const auto a = viveToFieldMm(fromX, fromY);
    const auto b = viveToFieldMm(toX, toY);
    if (std::hypot(b.first-a.first, b.second-a.second) < 1e-6) return NAN;
    return std::atan2(b.second-a.second, b.first-a.first)*180.0/3.14159265358979323846;
}

// Chassis coordinates in mm: +X forward, +Y left.
// Front (38,20), back (11,64): baseline (27,-44), length 51.6 mm.
// Keep point-to-target bearings above independent of the receiver mounting angle.
inline double viveRobotFieldHeading(double backX, double backY, double frontX, double frontY) {
    const double bearing = viveFieldHeading(backX, backY, frontX, frontY);
    const double mountingAngle = std::atan2(20.0-64.0, 38.0-11.0)*180.0/3.14159265358979323846;
    // Match the minimap: remove the measured receiver mounting angle.
    return std::remainder(bearing - mountingAngle, 360.0);
}
