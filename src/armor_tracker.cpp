#include "armor_tracker.hpp"
#include <algorithm>
#include <cmath>
#include <vector>

using namespace std;
using namespace cv;

ArmorTracker::ArmorTracker(int maxLostFrames, double maxJumpMm)
    : kf_(6, 3, 0, CV_64F),
      maxLostFrames_(maxLostFrames),
      maxJumpMm_(maxJumpMm) {
    setIdentity(kf_.transitionMatrix);

    // 只观测位置 [x, y, z]
    kf_.measurementMatrix = Mat::zeros(3, 6, CV_64F);
    kf_.measurementMatrix.at<double>(0, 0) = 1.0;
    kf_.measurementMatrix.at<double>(1, 1) = 1.0;
    kf_.measurementMatrix.at<double>(2, 2) = 1.0;

    // 速度过程噪声设大一些，方便跟随加减速和折返
    kf_.processNoiseCov = Mat::zeros(6, 6, CV_64F);
    kf_.processNoiseCov.at<double>(0, 0) = 25.0;
    kf_.processNoiseCov.at<double>(1, 1) = 25.0;
    kf_.processNoiseCov.at<double>(2, 2) = 25.0;
    kf_.processNoiseCov.at<double>(3, 3) = 2500.0;
    kf_.processNoiseCov.at<double>(4, 4) = 2500.0;
    kf_.processNoiseCov.at<double>(5, 5) = 2500.0;

    // 单目 PnP 深度 z 噪声大于水平 x/y
    kf_.measurementNoiseCov = Mat::zeros(3, 3, CV_64F);
    kf_.measurementNoiseCov.at<double>(0, 0) = 16.0;
    kf_.measurementNoiseCov.at<double>(1, 1) = 16.0;
    kf_.measurementNoiseCov.at<double>(2, 2) = 100.0;
}

void ArmorTracker::reset() {
    state_ = TrackState::LOST;
    lostFrames_ = 0;
}

void ArmorTracker::initState(const Vec3d& pos) {
    kf_.statePost = Mat::zeros(6, 1, CV_64F);
    kf_.statePost.at<double>(0) = pos[0];
    kf_.statePost.at<double>(1) = pos[1];
    kf_.statePost.at<double>(2) = pos[2];

    // 初始速度未知，给较大方差让前几帧尽快收敛
    kf_.errorCovPost = Mat::zeros(6, 6, CV_64F);
    kf_.errorCovPost.at<double>(0, 0) = 50.0;
    kf_.errorCovPost.at<double>(1, 1) = 50.0;
    kf_.errorCovPost.at<double>(2, 2) = 100.0;
    kf_.errorCovPost.at<double>(3, 3) = 5000.0;
    kf_.errorCovPost.at<double>(4, 4) = 5000.0;
    kf_.errorCovPost.at<double>(5, 5) = 5000.0;

    state_ = TrackState::TRACKING;
    lostFrames_ = 0;
}

TrackResult ArmorTracker::update(bool detected,
                                 const ArmorDetection& det,
                                 double dtSec,
                                 const Mat& K,
                                 const Mat& dist) {
    dtSec = clamp(dtSec, 0.005, 0.2);

    kf_.transitionMatrix.at<double>(0, 3) = dtSec;
    kf_.transitionMatrix.at<double>(1, 4) = dtSec;
    kf_.transitionMatrix.at<double>(2, 5) = dtSec;

    if (state_ == TrackState::LOST) {
        if (detected) {
            initState(det.tvec);
        }
        return buildResult(K, dist);
    }

    Mat pred = kf_.predict();
    Vec3d predPos(pred.at<double>(0), pred.at<double>(1), pred.at<double>(2));

    // 门控：单帧跳变太大认为是误检
    bool gatePass = detected && (norm(det.tvec - predPos) <= maxJumpMm_);

    if (gatePass) {
        Mat meas = (Mat_<double>(3, 1) << det.tvec[0], det.tvec[1], det.tvec[2]);
        kf_.correct(meas);
        state_ = TrackState::TRACKING;
        lostFrames_ = 0;
    } else {
        ++lostFrames_;
        if (lostFrames_ <= maxLostFrames_) {
            // 不调用 correct 时把预测值写回 statePost，保证连续预测推进
            kf_.statePre.copyTo(kf_.statePost);
            kf_.errorCovPre.copyTo(kf_.errorCovPost);
            state_ = TrackState::PREDICTING;
        } else {
            reset();
        }
    }

    return buildResult(K, dist);
}

TrackResult ArmorTracker::buildResult(const Mat& K, const Mat& dist) const {
    TrackResult res;
    res.state = state_;
    if (state_ == TrackState::LOST) return res;

    double tx = kf_.statePost.at<double>(0);
    double ty = kf_.statePost.at<double>(1);
    double tz = kf_.statePost.at<double>(2);
    double vx = kf_.statePost.at<double>(3);
    double vy = kf_.statePost.at<double>(4);
    double vz = kf_.statePost.at<double>(5);

    res.pos = Vec3d(tx, ty, tz);
    res.vel = Vec3d(vx, vy, vz);
    res.distanceMm = sqrt(tx * tx + ty * ty + tz * tz);
    res.thetaDeg = atan2(tx, tz) * (180.0 / CV_PI);

    if (tz > 1.0 && !K.empty()) {
        vector<Point3f> pt3 = {Point3f((float)tx, (float)ty, (float)tz)};
        vector<Point2f> pt2;
        Mat zeroVec = Mat::zeros(3, 1, CV_64F);
        projectPoints(pt3, zeroVec, zeroVec, K, dist, pt2);
        res.predCenter2d = pt2[0];
    }
    return res;
}
