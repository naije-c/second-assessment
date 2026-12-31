#pragma once

#include <opencv2/opencv.hpp>
#include <vector>

struct QrDetection {
    cv::Vec3d tvec{0.0, 0.0, 0.0};
    cv::Vec3d normal{0.0, 0.0, -1.0};
    double distanceMm = 0.0;
    double thetaDeg = 0.0;
    double alphaDeg = 0.0;
    std::vector<cv::Point2f> corners;
    cv::Point2f center2d{0.0f, 0.0f};
};

bool detectQr(const cv::Mat& image,
              const cv::Mat& K,
              const cv::Mat& dist,
              QrDetection& out,
              float sideMm = 70.0f);

void drawQr(cv::Mat& image, const QrDetection& det, bool locked = false);
