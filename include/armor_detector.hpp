#pragma once

#include <opencv2/opencv.hpp>
#include <vector>

struct ArmorDetection {
    cv::Vec3d tvec{0.0, 0.0, 0.0};
    cv::Vec3d rvec{0.0, 0.0, 0.0};
    double distanceMm = 0.0;
    double thetaDeg = 0.0;
    double alphaDeg = 0.0;
    std::vector<cv::Point2f> corners;
    cv::Point2f center2d{0.0f, 0.0f};
};

// 检测单帧蓝色灯条小装甲板并求解位姿，maxCenterX > 0 时只接受其左侧候选
bool detectArmor(const cv::Mat& image,
                 const cv::Mat& K,
                 const cv::Mat& dist,
                 ArmorDetection& out,
                 float centerSpanMm = 119.0f,
                 float barHeightMm = 40.0f,
                 float maxCenterX = -1.0f);

void drawArmor(cv::Mat& image, const ArmorDetection& det);
