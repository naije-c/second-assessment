#include "qr_detector.hpp"
#include <algorithm>
#include <cmath>
#include <string>

using namespace std;
using namespace cv;

bool detectQr(const Mat& image,
              const Mat& K,
              const Mat& dist,
              QrDetection& out,
              float sideMm) {
    if (image.empty() || K.empty()) return false;

    QRCodeDetector detector;
    vector<Point2f> corners;
    if (!detector.detect(image, corners) || corners.size() != 4) {
        return false;
    }
    if (!isContourConvex(corners)) return false;

    // 统一成顺时针顺序，和下面 3D 角点一一对应
    if (contourArea(corners, true) < 0) {
        reverse(corners.begin() + 1, corners.end());
    }

    float h = sideMm / 2.0f;
    vector<Point3f> objectPoints = {
        {-h, h, 0.0f},
        {h, h, 0.0f},
        {h, -h, 0.0f},
        {-h, -h, 0.0f}
    };

    Mat rvec, tvec;
    if (!solvePnP(objectPoints, corners, K, dist, rvec, tvec, false, SOLVEPNP_IPPE_SQUARE)) {
        return false;
    }

    double tx = tvec.at<double>(0);
    double ty = tvec.at<double>(1);
    double tz = tvec.at<double>(2);
    if (tz <= 0.0) return false;

    double q = sqrt(tx * tx + ty * ty + tz * tz);
    constexpr double RAD2DEG = 180.0 / CV_PI;

    Mat R;
    Rodrigues(rvec, R);
    double nx = R.at<double>(0, 2);
    double ny = R.at<double>(1, 2);
    double nz = R.at<double>(2, 2);

    double cosAlpha = clamp((nx * (-tx) + ny * (-ty) + nz * (-tz)) / q, -1.0, 1.0);

    out.tvec = Vec3d(tx, ty, tz);
    out.normal = Vec3d(nx, ny, nz);
    out.distanceMm = q;
    out.thetaDeg = atan2(tx, tz) * RAD2DEG;
    out.alphaDeg = acos(cosAlpha) * RAD2DEG;
    out.corners = corners;
    out.center2d = (corners[0] + corners[1] + corners[2] + corners[3]) * 0.25f;
    return true;
}

void drawQr(Mat& image, const QrDetection& det, bool locked) {
    if (det.corners.size() != 4) return;
    Scalar boxColor = locked ? Scalar(0, 220, 120) : Scalar(0, 255, 0);
    for (int i = 0; i < 4; ++i) {
        line(image, det.corners[i], det.corners[(i + 1) % 4], boxColor, 2, LINE_AA);
    }
    circle(image, det.center2d, 4, Scalar(0, 0, 255), -1);
    string tag = locked ? "QR [LOCK]" : "QR";
    putText(image, tag, det.corners[0] + Point2f(-10, -8),
            FONT_HERSHEY_SIMPLEX, 0.5, boxColor, 1, LINE_AA);
}
