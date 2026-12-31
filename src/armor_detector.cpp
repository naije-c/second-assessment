#include "armor_detector.hpp"
#include <algorithm>
#include <cmath>
#include <string>

using namespace std;
using namespace cv;

namespace {

struct LightBar {
    Point2f top;
    Point2f bottom;
    Point2f center;
    float length;
    float width;
};

} // namespace

bool detectArmor(const Mat& image,
                 const Mat& K,
                 const Mat& dist,
                 ArmorDetection& out,
                 float centerSpanMm,
                 float barHeightMm,
                 float maxCenterX) {
    if (image.empty() || K.empty()) return false;

    // B - R 通道相减提取蓝色灯条，闭运算尽量补回过曝发白的中心
    vector<Mat> channels;
    split(image, channels);
    Mat blueDiff, mask;
    subtract(channels[0], channels[2], blueDiff);
    threshold(blueDiff, mask, 60, 255, THRESH_BINARY);

    Mat kernel = getStructuringElement(MORPH_RECT, Size(5, 5));
    morphologyEx(mask, mask, MORPH_CLOSE, kernel);

    vector<vector<Point>> contours;
    findContours(mask, contours, RETR_EXTERNAL, CHAIN_APPROX_SIMPLE);

    vector<LightBar> bars;
    constexpr double RAD2DEG = 180.0 / CV_PI;

    for (const auto& cnt : contours) {
        if (contourArea(cnt) < 15.0) continue;

        // 用最小外接旋转矩形的短边中点求灯条中轴线端点
        RotatedRect rect = minAreaRect(cnt);
        Point2f pts[4];
        rect.points(pts);

        float d01 = norm(pts[0] - pts[1]);
        float d12 = norm(pts[1] - pts[2]);
        Point2f p1, p2;
        float barW;
        if (d01 < d12) {
            p1 = (pts[0] + pts[1]) * 0.5f;
            p2 = (pts[2] + pts[3]) * 0.5f;
            barW = d01;
        } else {
            p1 = (pts[1] + pts[2]) * 0.5f;
            p2 = (pts[3] + pts[0]) * 0.5f;
            barW = d12;
        }

        Point2f top = (p1.y < p2.y) ? p1 : p2;
        Point2f bottom = (p1.y < p2.y) ? p2 : p1;
        Point2f center = (top + bottom) * 0.5f;
        if (maxCenterX > 0.0f && center.x >= maxCenterX) continue;

        float barLen = norm(bottom - top);
        float aspect = barLen / max(barW, 1.0f);
        float tiltDeg = fabs(atan2(bottom.x - top.x, bottom.y - top.y)) * RAD2DEG;

        // 过滤噪声：够长、细长条（40/8 = 5）、近似竖直
        if (barLen < 10.0f || aspect < 1.5f || aspect > 12.0f || tiltDeg > 30.0f) continue;

        bars.push_back({top, bottom, center, barLen, barW});
    }

    sort(bars.begin(), bars.end(), [](const LightBar& a, const LightBar& b) {
        return a.center.x < b.center.x;
    });

    int bestL = -1, bestR = -1;
    float bestScore = 1e9f;
    float idealRatio = centerSpanMm / barHeightMm;

    // 候选灯条经过筛选后通常很少，直接两两枚举找最接近 119/40 的一对
    for (int i = 0; i < (int)bars.size(); ++i) {
        for (int j = i + 1; j < (int)bars.size(); ++j) {
            const auto& L = bars[i];
            const auto& R = bars[j];
            float avgLen = 0.5f * (L.length + R.length);
            float lenRatio = max(L.length, R.length) / min(L.length, R.length);
            float dy = fabs(L.center.y - R.center.y);
            float dx = R.center.x - L.center.x;
            float spanRatio = dx / avgLen;

            if (lenRatio > 1.6f || dy > avgLen * 0.6f) continue;
            if (spanRatio < 1.2f || spanRatio > 4.8f) continue;

            float score = fabs(spanRatio - idealRatio);
            if (score < bestScore) {
                bestScore = score;
                bestL = i;
                bestR = j;
            }
        }
    }

    if (bestL < 0) return false;

    out.corners = {
        bars[bestL].top,
        bars[bestR].top,
        bars[bestR].bottom,
        bars[bestL].bottom
    };
    out.center2d = (out.corners[0] + out.corners[1] + out.corners[2] + out.corners[3]) * 0.25f;

    float hw = centerSpanMm / 2.0f;
    float hh = barHeightMm / 2.0f;
    vector<Point3f> objectPoints = {
        {-hw, hh, 0.0f},
        {hw, hh, 0.0f},
        {hw, -hh, 0.0f},
        {-hw, -hh, 0.0f}
    };

    Mat rvecMat, tvecMat;
    if (!solvePnP(objectPoints, out.corners, K, dist, rvecMat, tvecMat, false, SOLVEPNP_IPPE)) {
        return false;
    }

    double tx = tvecMat.at<double>(0);
    double ty = tvecMat.at<double>(1);
    double tz = tvecMat.at<double>(2);
    if (tz <= 0.0) return false;

    out.tvec = Vec3d(tx, ty, tz);
    out.rvec = Vec3d(rvecMat.at<double>(0), rvecMat.at<double>(1), rvecMat.at<double>(2));
    out.distanceMm = sqrt(tx * tx + ty * ty + tz * tz);
    out.thetaDeg = atan2(tx, tz) * RAD2DEG;

    Mat R;
    Rodrigues(rvecMat, R);
    double nx = R.at<double>(0, 2);
    double ny = R.at<double>(1, 2);
    double nz = R.at<double>(2, 2);
    double cosAlpha = clamp((nx * (-tx) + ny * (-ty) + nz * (-tz)) / out.distanceMm, -1.0, 1.0);
    out.alphaDeg = acos(cosAlpha) * RAD2DEG;

    return true;
}

void drawArmor(Mat& image, const ArmorDetection& det) {
    if (det.corners.size() != 4) return;
    for (int i = 0; i < 4; ++i) {
        line(image, det.corners[i], det.corners[(i + 1) % 4], Scalar(0, 255, 0), 2);
        putText(image, to_string(i), det.corners[i],
                FONT_HERSHEY_SIMPLEX, 0.5, Scalar(0, 0, 255), 1, LINE_AA);
    }
    circle(image, det.center2d, 4, Scalar(0, 255, 255), -1);
}
