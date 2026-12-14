#include <opencv2/opencv.hpp>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

using namespace std;
using namespace cv;

int main(int argc, char** argv) {

    string imagePath = (argc >= 2) ? argv[1] : "debug/preview/live.jpg";
    float sideMm = (argc >= 3) ? stof(argv[2]) : 70.0f;

    Mat image = imread(imagePath);
    if (image.empty()) {
        cerr << "读取图片失败"  << imagePath << endl;
        return 1;
    }

    //导入相机参数
    FileStorage fs("config/camera.yml", FileStorage::READ);
    if (!fs.isOpened()) {
        cerr << "打开 config/camera.yml 失败" << endl;
        return 1;
    }
    Mat K, dist;
    fs["camera_matrix"] >> K;
    fs["dist_coeffs"] >> dist;

    QRCodeDetector detector;
    vector<Point2f> corners;
    if (!detector.detect(image, corners) || corners.size() != 4) {
        cerr << "未检测到二维码" << endl;
        return 2;
    }
    if (contourArea(corners, true) < 0) {
        reverse(corners.begin() + 1, corners.end());
    }

    // 定位坐标方向（+X右、+Y上、+Z外）
    float h = sideMm / 2.0f;
    vector<Point3f> objectPoints = {
        {-h,  h, 0.0f},
        { h,  h, 0.0f},
        { h, -h, 0.0f},
        {-h, -h, 0.0f}
    };

    // 调用solvePnP，获取图中二维码参数
    Mat rvec, tvec;
    solvePnP(objectPoints, corners, K, dist, rvec, tvec, false, SOLVEPNP_IPPE_SQUARE);

    // 直线距离q
    double tx = tvec.at<double>(0);
    double ty = tvec.at<double>(1);
    double tz = tvec.at<double>(2);
    double q = sqrt(tx * tx + ty * ty + tz * tz);

    // 水平方位角
    constexpr double RAD2DEG = 180.0 / CV_PI;
    double theta = atan2(tx, tz) * RAD2DEG;

    // 获取二维码中心的向量
    Mat R;
    Rodrigues(rvec, R);
    double nx = R.at<double>(0, 2);
    double ny = R.at<double>(1, 2);
    double nz = R.at<double>(2, 2);

    // 求二维码倾角
    double cosAlpha = (nx * (-tx) + ny * (-ty) + nz * (-tz)) / q;
    cosAlpha = clamp(cosAlpha, -1.0, 1.0);
    double alpha = acos(cosAlpha) * RAD2DEG;

    // 终端输出结果，并画绿框与角点编号保存调试图
    cout << fixed << setprecision(2)
         << "q = " << q << " mm, "
         << "theta = " << theta << " deg, "
         << "alpha = " << alpha << " deg" << endl;
    for (int i = 0; i < 4; ++i) {
        line(image, corners[i], corners[(i + 1) % 4], Scalar(0, 255, 0), 2);
        putText(image, to_string(i), corners[i],
                FONT_HERSHEY_SIMPLEX, 0.7, Scalar(0, 0, 255), 2);
    }
    imwrite("debug/qr-corners.jpg", image);

    return 0;
}