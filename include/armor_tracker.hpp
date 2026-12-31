#pragma once

#include "armor_detector.hpp"
#include <opencv2/opencv.hpp>

enum class TrackState {
    LOST,
    TRACKING,
    PREDICTING
};

struct TrackResult {
    TrackState state = TrackState::LOST;
    cv::Vec3d pos{0.0, 0.0, 0.0};
    cv::Vec3d vel{0.0, 0.0, 0.0};
    double distanceMm = 0.0;
    double thetaDeg = 0.0;
    cv::Point2f predCenter2d{0.0f, 0.0f};
};

// 6 维匀速卡尔曼跟踪器（状态量 [x, y, z, vx, vy, vz]）
class ArmorTracker {
public:
    explicit ArmorTracker(int maxLostFrames = 5, double maxJumpMm = 180.0);

    TrackResult update(bool detected,
                       const ArmorDetection& det,
                       double dtSec,
                       const cv::Mat& K,
                       const cv::Mat& dist);

    void reset();

private:
    void initState(const cv::Vec3d& pos);
    TrackResult buildResult(const cv::Mat& K, const cv::Mat& dist) const;

    cv::KalmanFilter kf_;
    TrackState state_ = TrackState::LOST;
    int lostFrames_ = 0;
    int maxLostFrames_;
    double maxJumpMm_;
};
