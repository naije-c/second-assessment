#include "armor_detector.hpp"
#include "armor_tracker.hpp"
#include "geometry.hpp"
#include "protocol.hpp"
#include "qr_detector.hpp"
#include "serial_port.hpp"
#include <opencv2/opencv.hpp>
#include <chrono>
#include <cstdio>
#include <deque>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

using namespace std;
using namespace cv;

static const char* stateName(TrackState s) {
    switch (s) {
        case TrackState::TRACKING: return "TRACK";
        case TrackState::PREDICTING: return "PRED ";
        default: return "LOST ";
    }
}

int main(int argc, char** argv) {
    // 参数1：摄像头设备（默认 /dev/video0）；参数2（可选）：串口设备（传入即开启瞄准下发）
    string device = (argc >= 2) ? argv[1] : "/dev/video0";
    string serialDev = (argc >= 3) ? argv[2] : "";

    // 读取相机内参和标定分辨率
    FileStorage fs("config/camera.yml", FileStorage::READ);
    if (!fs.isOpened()) {
        cerr << "打开 config/camera.yml 失败" << endl;
        return 1;
    }
    Mat K, dist;
    fs["camera_matrix"] >> K;
    fs["dist_coeffs"] >> dist;
    int calW = 640, calH = 480;
    if (!fs["image_width"].empty()) fs["image_width"] >> calW;
    if (!fs["image_height"].empty()) fs["image_height"] >> calH;

    VideoCapture cap(device, CAP_V4L2);
    if (!cap.isOpened()) {
        cerr << "没有读取到摄像头：" << device << endl;
        return 1;
    }
    cap.set(CAP_PROP_FRAME_WIDTH, calW);
    cap.set(CAP_PROP_FRAME_HEIGHT, calH);
    filesystem::create_directories("debug/preview");

    // 传入串口参数时打开与 DM-02 的通信链路
    SerialPort serial;
    if (!serialDev.empty()) {
        if (!serial.open(serialDev, 115200)) {
            cerr << "打开串口失败：" << serialDev << endl;
            return 1;
        }
        cout << "串口已打开：" << serialDev << " (115200 8N1)" << endl;
    }

    ArmorTracker tracker(5, 180.0);
    deque<Point2f> trail;

    // 相机和二维码固定不动，前 10 帧有效检测取平均后锁存，并过滤明显跳变帧
    constexpr int QR_LOCK_SAMPLES = 10;
    int qrSamples = 0;
    bool qrLocked = false;
    Vec3d qrTvecSum(0.0, 0.0, 0.0);
    Vec3d qrNormSum(0.0, 0.0, 0.0);
    Point2f qrCenterSum(0.0f, 0.0f);
    vector<Point2f> qrCornersSum(4, Point2f(0.0f, 0.0f));
    QrDetection qrPose;

    using Clock = chrono::steady_clock;
    auto prevTime = Clock::now();
    auto nextPreview = Clock::now();
    auto nextPrint = Clock::now();
    auto nextTx = Clock::now();

    int frameIdx = 0;
    bool firstFrame = true;
    Mat frame;

    while (cap.read(frame)) {
        if (frame.empty()) {
            cerr << "读取摄像头画面失败（空帧）" << endl;
            return 2;
        }
        if (firstFrame) {
            cout << "摄像头已打开：" << device << " (" << frame.cols << "x" << frame.rows << ")" << endl;
            if (frame.cols != calW || frame.rows != calH) {
                cerr << "警告：实际分辨率与标定分辨率 " << calW << "x" << calH << " 不一致，测距结果会失真" << endl;
            }
            firstFrame = false;
        }

        auto t0 = Clock::now();
        double dt = chrono::duration<double>(t0 - prevTime).count();
        prevTime = t0;

        // 二维码检测与多帧平均锁存（锁存期间电机尚未转动，用来确定初始箭头基准）
        if (!qrLocked) {
            QrDetection curQr;
            if (detectQr(frame, K, dist, curQr, 70.0f)) {
                bool outlier = (qrSamples > 0) &&
                               (norm(curQr.tvec - qrPose.tvec) > 80.0 ||
                                norm(curQr.normal - qrPose.normal) > 0.35);
                if (!outlier) {
                    ++qrSamples;
                    qrTvecSum += curQr.tvec;
                    qrNormSum += curQr.normal;
                    qrCenterSum += curQr.center2d;
                    for (int i = 0; i < 4; ++i) qrCornersSum[i] += curQr.corners[i];

                    qrPose.tvec = qrTvecSum * (1.0 / qrSamples);
                    Vec3d avgN = qrNormSum * (1.0 / qrSamples);
                    double nLen = norm(avgN);
                    qrPose.normal = (nLen > 1e-6) ? (avgN * (1.0 / nLen)) : curQr.normal;
                    qrPose.distanceMm = norm(qrPose.tvec);
                    qrPose.thetaDeg = atan2(qrPose.tvec[0], qrPose.tvec[2]) * (180.0 / CV_PI);

                    double cosAlpha = clamp(
                        qrPose.normal.dot(-qrPose.tvec) / max(qrPose.distanceMm, 1e-6),
                        -1.0, 1.0);
                    qrPose.alphaDeg = acos(cosAlpha) * (180.0 / CV_PI);

                    qrPose.center2d = qrCenterSum * (1.0f / qrSamples);
                    qrPose.corners.resize(4);
                    for (int i = 0; i < 4; ++i) {
                        qrPose.corners[i] = qrCornersSum[i] * (1.0f / qrSamples);
                    }

                    if (qrSamples >= QR_LOCK_SAMPLES) {
                        qrLocked = true;
                    }
                }
            }
        }

        // 装甲板必在二维码左侧，二维码检出后只在其左侧寻找蓝灯条
        ArmorDetection armorDet;
        float maxArmorX = (qrSamples > 0) ? qrPose.center2d.x : -1.0f;
        bool armorDetected = detectArmor(frame, K, dist, armorDet, 119.0f, 40.0f, maxArmorX);
        TrackResult tr = tracker.update(armorDetected, armorDet, dt, K, dist);

        GeometryResult geo;
        if (qrSamples > 0 && tr.state != TrackState::LOST) {
            geo = solveGeometry(qrPose.tvec, tr.pos, qrPose.normal);
        }

        auto t1 = Clock::now();
        ++frameIdx;

        // 串口下发瞄准帧（上限 50Hz）：必须等二维码锁存完成后才发 valid=1，避免锁存中途带动电机
        if (serial.isOpen() && t1 >= nextTx) {
            nextTx = t1 + chrono::milliseconds(20);
            uint8_t payload[9] = {};
            if (qrLocked && geo.valid) {
                payload[0] = 1;
                proto::packFloat(payload + 1, static_cast<float>(geo.targetYawRad));
                proto::packFloat(payload + 5, static_cast<float>(geo.lMm));
            } else {
                payload[0] = 0;
                proto::packFloat(payload + 1, 0.0f);
                proto::packFloat(payload + 5, 0.0f);
            }
            serial.sendFrame(proto::CMD_AIM, payload, 9);
        }

        // 终端 5Hz 输出结果
        if (t1 >= nextPrint) {
            nextPrint = t1 + chrono::milliseconds(200);
            cout << fixed << setprecision(2)
                 << "frame=" << setw(4) << frameIdx
                 << " [" << stateName(tr.state) << "]";
            if (geo.valid) {
                cout << " l=" << setw(6) << geo.lMm << "mm"
                     << " phi=" << setw(6) << geo.phiDeg << "deg"
                     << " yaw=" << setw(6) << geo.targetYawDeg << "deg"
                     << " (q=" << geo.qMm << "mm, v=" << geo.vMm
                     << "mm, qr_alpha=" << qrPose.alphaDeg << "deg)";
                if (serial.isOpen()) {
                    cout << (qrLocked ? " [TX]" : " [LOCKING]");
                }
            } else {
                cout << " waiting target (qr=" << qrSamples << ")";
            }
            cout << endl;
        }

        // 每 100ms 更新一次无头预览图
        if (t1 >= nextPreview) {
            nextPreview = t1 + chrono::milliseconds(100);

            if (qrSamples > 0) drawQr(frame, qrPose, qrLocked);
            if (armorDetected) drawArmor(frame, armorDet);

            if (tr.state != TrackState::LOST) {
                trail.push_back(tr.predCenter2d);
                if (trail.size() > 35) trail.pop_front();
                for (size_t i = 1; i < trail.size(); ++i) {
                    line(frame, trail[i - 1], trail[i], Scalar(255, 220, 0), 2, LINE_AA);
                }
                Scalar dotColor = (tr.state == TrackState::TRACKING)
                                      ? Scalar(255, 255, 0)
                                      : Scalar(0, 165, 255);
                circle(frame, tr.predCenter2d, 6, dotColor, 2, LINE_AA);
            } else {
                trail.clear();
            }

            if (geo.valid) {
                line(frame, qrPose.center2d, tr.predCenter2d, Scalar(0, 80, 255), 2, LINE_AA);
                Point2f mid = (qrPose.center2d + tr.predCenter2d) * 0.5f;
                ostringstream lbl;
                lbl << fixed << setprecision(1) << "l=" << geo.lMm << "mm";
                putText(frame, lbl.str(), mid + Point2f(-35, -10),
                        FONT_HERSHEY_SIMPLEX, 0.5, Scalar(0, 255, 255), 1, LINE_AA);
                ostringstream plbl;
                plbl << fixed << setprecision(1) << "phi=" << geo.phiDeg
                     << " yaw=" << geo.targetYawDeg;
                putText(frame, plbl.str(), qrPose.center2d + Point2f(-55, 62),
                        FONT_HERSHEY_SIMPLEX, 0.45, Scalar(0, 200, 255), 1, LINE_AA);
            }

            ostringstream hud;
            hud << fixed << setprecision(1)
                << "#" << frameIdx << " [" << stateName(tr.state) << "] ";
            if (geo.valid) {
                hud << "l=" << geo.lMm << "mm phi=" << geo.phiDeg << " yaw=" << geo.targetYawDeg;
            } else if (qrSamples == 0) {
                hud << "waiting QR...";
            } else {
                hud << "armor lost";
            }
            rectangle(frame, Point(0, 0), Point(frame.cols, 28), Scalar(0, 0, 0), FILLED);
            putText(frame, hud.str(), Point(8, 20),
                    FONT_HERSHEY_SIMPLEX, 0.5, Scalar(0, 255, 255), 1, LINE_AA);

            imwrite("debug/preview/next.jpg", frame, {IMWRITE_JPEG_QUALITY, 90});
            rename("debug/preview/next.jpg", "debug/preview/live.jpg");
        }
    }

    cerr << "摄像头视频流意外中断" << endl;
    return 2;
}
