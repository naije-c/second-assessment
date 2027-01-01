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
    // 箭头从初始朝向转到指向装甲板中心所需的水平偏航角（俯视逆时针为正）
    double targetYawRad = 0.0;
    double targetYawDeg = 0.0;
};

// 在相机水平面 (X, Z) 内计算间距 l、夹角 phi 以及箭头需转动的水平偏航角
inline GeometryResult solveGeometry(const cv::Vec3d& tQr,
                                    const cv::Vec3d& tArmor,
                                    const cv::Vec3d& qrNormal = cv::Vec3d(0.0, 0.0, -1.0)) {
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

    // 直接用二维码正面法向量 (nx, nz) 求与目标方向的夹角，再补上箭头相对法向的 +90 度偏移
    double nLen = std::hypot(qrNormal[0], qrNormal[2]);
    // 防除零，避免出现极端情况
    if (nLen > 1e-6) {
        double nx = qrNormal[0] / nLen;
        double nz = qrNormal[2] / nLen;
        double cross = nx * dz - nz * dx;                  // 求直角三角形的该角的对边
        double dot = nx * dx + nz * dz;                    // 求邻边
        double yawRad = std::atan2(cross, dot) + CV_PI * 0.5; // arctan 求出需要旋转的度数，并补回箭头与法向的 90 度差
        if (yawRad > CV_PI) yawRad -= 2.0 * CV_PI;
        if (yawRad <= -CV_PI) yawRad += 2.0 * CV_PI;
        res.targetYawRad = yawRad;
        res.targetYawDeg = res.targetYawRad * RAD2DEG;
    }

    res.valid = true;
    res.lMm = l;
    res.phiDeg = std::acos(cosPhi) * RAD2DEG;
    res.camAngleDeg = std::acos(cosCam) * RAD2DEG;
    res.qMm = q;
    res.vMm = v;
    return res;
}
