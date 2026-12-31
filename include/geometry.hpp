#pragma once

#include <opencv2/opencv.hpp>
#include <algorithm>
#include <cmath>

struct GeometryResult {
    bool valid = false;
    double lMm = 0.0;
    double phiDeg = 0.0;
    double camAngleDeg = 0.0;
    double qMm = 0.0;
    double vMm = 0.0;
};

// 在相机水平面 (X, Z) 内计算二维码与装甲板间距 l 及二维码顶点夹角 phi
inline GeometryResult solveGeometry(const cv::Vec3d& tQr, const cv::Vec3d& tArmor) {
    GeometryResult res;

    double qx = tQr[0], qz = tQr[2];
    double ax = tArmor[0], az = tArmor[2];

    double q = std::hypot(qx, qz);
    double v = std::hypot(ax, az);

    double dx = ax - qx;
    double dz = az - qz;
    double l = std::hypot(dx, dz);

    if (q < 1e-3 || v < 1e-3 || l < 1e-3) {
        return res;
    }

    constexpr double RAD2DEG = 180.0 / CV_PI;

    // QR->Camera 向量 (-qx, -qz) 与 QR->Armor 向量 (dx, dz) 的夹角即 phi
    double cosPhi = ((-qx) * dx + (-qz) * dz) / (q * l);
    cosPhi = std::clamp(cosPhi, -1.0, 1.0);

    double cosCam = (qx * ax + qz * az) / (q * v);
    cosCam = std::clamp(cosCam, -1.0, 1.0);

    res.valid = true;
    res.lMm = l;
    res.phiDeg = std::acos(cosPhi) * RAD2DEG;
    res.camAngleDeg = std::acos(cosCam) * RAD2DEG;
    res.qMm = q;
    res.vMm = v;
    return res;
}
