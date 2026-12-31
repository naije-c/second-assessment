#include <opencv2/opencv.hpp>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

using namespace std;
using namespace cv;

// 描述一根检测到的蓝色灯条
struct LightBar {
    Point2f top;     // 灯条中轴线上端点
    Point2f bottom;  // 灯条中轴线下端点
    Point2f center;  // 灯条中心
    float length;    // 灯条长度（像素）
    float width;     // 灯条宽度（像素）
};

int main(int argc, char** argv) {
    // 读取命令行参数：./build/armor_pose [图片路径] [两灯条中心距mm] [灯条高mm]
    // 图中数据 127 mm、灯条宽 8 mm → 中心距 = 127 - 8 = 119 mm，高 = 40 mm
    string imagePath = (argc >= 2) ? argv[1] : "debug/preview/live.jpg";
    float centerSpanMm = (argc >= 3) ? stof(argv[2]) : 119.0f;
    float barHeightMm  = (argc >= 4) ? stof(argv[3]) : 40.0f;

    // 读取图片，得到内参 K 和畸变系数 dist
    Mat image = imread(imagePath);
    if (image.empty()) {
        cerr << "读取图片失败：" << imagePath << endl;
        return 1;
    }

    FileStorage fs("config/camera.yml", FileStorage::READ);
    if (!fs.isOpened()) {
        cerr << "打开 config/camera.yml 失败" << endl;
        return 1;
    }
    Mat K, dist;
    fs["camera_matrix"] >> K;
    fs["dist_coeffs"] >> dist;

    // 提取蓝色灯条掩码：通道相减 (B - R) 抗环境光，白灰背景相减≈0直接消失
    // 原理：灯条为蓝色，B 的值较高，通过 (B - R) 来区分出灯条的效果较明显
    vector<Mat> channels;
    // channels[0]=B, [1]=G, [2]=R
    split(image, channels);
    Mat blueDiff, mask;
    // B - R（负值自动截断为 0）
    subtract(channels[0], channels[2], blueDiff);
    threshold(blueDiff, mask, 60, 255, THRESH_BINARY);
    // 闭运算填补小空洞（如果灯条中心过曝发白，通过 RETR_EXTERNAL 来保住完整轮廓）
    Mat kernel = getStructuringElement(MORPH_RECT, Size(3, 3));
    morphologyEx(mask, mask, MORPH_CLOSE, kernel);

    // 找外轮廓并筛选单个蓝色灯条
    vector<vector<Point>> contours;
    findContours(mask, contours, RETR_EXTERNAL, CHAIN_APPROX_SIMPLE);

    vector<LightBar> bars;
    constexpr double RAD2DEG = 180.0 / CV_PI;

    for (const auto& cnt : contours) {
        if (contourArea(cnt) < 15.0) continue;

        // 套上一个面积最小的斜矩形，通过矩形的四个角点来求出灯条对应矩形的中轴线上下端点
        RotatedRect rect = minAreaRect(cnt);
        Point2f pts[4];
        rect.points(pts);

        float d01 = norm(pts[0] - pts[1]);
        float d12 = norm(pts[1] - pts[2]);
        Point2f p1, p2;
        float barW;
        if (d01 < d12) {
            // (0,1) 和 (2,3) 是两条短边，取它们的中点即中轴线两端
            p1 = (pts[0] + pts[1]) * 0.5f;
            p2 = (pts[2] + pts[3]) * 0.5f;
            barW = d01;
        } else {
            p1 = (pts[1] + pts[2]) * 0.5f;
            p2 = (pts[3] + pts[0]) * 0.5f;
            barW = d12;
        }

        // Y轴从上到下增大，由此可以区分灯条的中轴线的上下端点
        Point2f top = (p1.y < p2.y) ? p1 : p2;
        Point2f bottom = (p1.y < p2.y) ? p2 : p1;
        float barLen = norm(bottom - top);
        float aspect = barLen / max(barW, 1.0f);
        float tiltDeg = fabs(atan2(bottom.x - top.x, bottom.y - top.y)) * RAD2DEG;

        // 过滤噪声：够长、细长条（标准 40/8 = 5）、近似竖直
        if (barLen < 10.0f || aspect < 1.5f || aspect > 12.0f || tiltDeg > 30.0f) continue;

        bars.push_back({top, bottom, (top + bottom) * 0.5f, barLen, barW});
    }

    // 两两配对左右灯条，选出最符合小装甲板比例 (119/40 ≈ 2.975) 的一对
    sort(bars.begin(), bars.end(), [](const LightBar& a, const LightBar& b) {
        return a.center.x < b.center.x;
    });

    int bestL = -1, bestR = -1;
    float bestScore = 1e9f;
    float idealRatio = centerSpanMm / barHeightMm;

    // 暴力枚举暴力炸（大雾）
    // 前面已经经过筛选，除掉了比较不合理的数据
    // 可能出现的候选应该不会超过个位数，双层循环的时间复杂度应该没有问题（应该？）
    for (int i = 0; i < (int)bars.size(); ++i) {
        for (int j = i + 1; j < (int)bars.size(); ++j) {
            const auto& L = bars[i];
            const auto& R = bars[j];
            float avgLen = 0.5f * (L.length + R.length);
            float lenRatio = max(L.length, R.length) / min(L.length, R.length);
            float dy = fabs(L.center.y - R.center.y);
            float dx = R.center.x - L.center.x;
            float spanRatio = dx / avgLen;

            // 左右灯条等高、基本水平对齐、跨度比例合理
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

    if (bestL < 0) {
        cerr << "未检测到有效装甲板（候选灯条数：" << bars.size() << "）" << endl;
        return 2;
    }

    // 组装 4 个角点并调用 PnP（实现方法和识别二维码的部分类似）
    // 顺时针顺序：左上 → 右上 → 右下 → 左下
    vector<Point2f> corners = {
        bars[bestL].top,
        bars[bestR].top,
        bars[bestR].bottom,
        bars[bestL].bottom
    };

    float hw = centerSpanMm / 2.0f;  // 半宽 59.5 mm
    float hh = barHeightMm  / 2.0f;  // 半高 20.0 mm
    vector<Point3f> objectPoints = {
        {-hw,  hh, 0.0f},
        { hw,  hh, 0.0f},
        { hw, -hh, 0.0f},
        {-hw, -hh, 0.0f}
    };

    Mat rvec, tvec;
    // 因为装甲板是长方形不是正方形，用 SOLVEPNP_IPPE
    solvePnP(objectPoints, corners, K, dist, rvec, tvec, false, SOLVEPNP_IPPE);

    // 最后换算距离 v、水平方位角 theta、装甲板倾角 alpha
    double tx = tvec.at<double>(0);
    double ty = tvec.at<double>(1);
    double tz = tvec.at<double>(2);
    double distMm = sqrt(tx * tx + ty * ty + tz * tz);
    double theta = atan2(tx, tz) * RAD2DEG;

    Mat R;
    Rodrigues(rvec, R);
    double nx = R.at<double>(0, 2);
    double ny = R.at<double>(1, 2);
    double nz = R.at<double>(2, 2);
    double cosAlpha = clamp((nx * (-tx) + ny * (-ty) + nz * (-tz)) / distMm, -1.0, 1.0);
    double alpha = acos(cosAlpha) * RAD2DEG;

    cout << fixed << setprecision(2)
         << "v = " << distMm << " mm, "
         << "theta = " << theta << " deg, "
         << "alpha = " << alpha << " deg" << endl;

    // 画框与中心点保存调试图
    for (int i = 0; i < 4; ++i) {
        line(image, corners[i], corners[(i + 1) % 4], Scalar(0, 255, 0), 2);
        putText(image, to_string(i), corners[i],
                FONT_HERSHEY_SIMPLEX, 0.6, Scalar(0, 0, 255), 2);
    }
    Point2f armorCenter = (corners[0] + corners[1] + corners[2] + corners[3]) * 0.25f;
    circle(image, armorCenter, 4, Scalar(0, 255, 255), -1);
    imwrite("debug/armor-corners.jpg", image);

    return 0;
}