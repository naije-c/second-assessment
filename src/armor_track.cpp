#include "armor_detector.hpp"
#include "armor_tracker.hpp"
#include <opencv2/opencv.hpp>
#include <chrono>
#include <cstdio>
#include <deque>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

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
    string source = (argc >= 2) ? argv[1] : "/dev/video0";
    string outVideoPath = (argc >= 3) ? argv[2] : "debug/armor-track-out.mp4";
    bool isCamera = (source.rfind("/dev/", 0) == 0);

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

    VideoCapture cap = isCamera ? VideoCapture(source, CAP_V4L2) : VideoCapture(source);
    if (!cap.isOpened()) {
        cerr << "打开输入源失败：" << source << endl;
        return 1;
    }
    if (isCamera) {
        cap.set(CAP_PROP_FRAME_WIDTH, calW);
        cap.set(CAP_PROP_FRAME_HEIGHT, calH);
        filesystem::create_directories("debug/preview");
    }

    double videoFps = cap.get(CAP_PROP_FPS);
    if (videoFps <= 1.0 || videoFps > 240.0) videoFps = 30.0;

    VideoWriter writer;
    ArmorTracker tracker(5, 180.0);
    deque<Point2f> trail;

    using Clock = chrono::steady_clock;
    auto prevTime = Clock::now();
    auto nextPreview = Clock::now();
    auto nextPrint = Clock::now();

    int frameIdx = 0, trackCnt = 0, predCnt = 0, lostCnt = 0;
    double totalProcMs = 0.0;
    bool checkedSize = false;

    Mat frame;
    while (cap.read(frame)) {
        if (frame.empty()) break;
        if (!checkedSize) {
            if (frame.cols != calW || frame.rows != calH) {
                cerr << "警告：当前分辨率 " << frame.cols << "x" << frame.rows
                     << " 与标定分辨率 " << calW << "x" << calH << " 不一致" << endl;
            }
            checkedSize = true;
        }

        auto t0 = Clock::now();
        double dt = isCamera ? chrono::duration<double>(t0 - prevTime).count() : (1.0 / videoFps);
        prevTime = t0;

        if (!isCamera && !writer.isOpened()) {
            int fourcc = VideoWriter::fourcc('m', 'p', '4', 'v');
            writer.open(outVideoPath, fourcc, videoFps, frame.size());
        }

        ArmorDetection det;
        bool detected = detectArmor(frame, K, dist, det);
        TrackResult tr = tracker.update(detected, det, dt, K, dist);

        auto t1 = Clock::now();
        double procMs = chrono::duration<double, milli>(t1 - t0).count();
        totalProcMs += procMs;
        ++frameIdx;

        if (tr.state == TrackState::TRACKING) {
            ++trackCnt;
        } else if (tr.state == TrackState::PREDICTING) {
            ++predCnt;
        } else {
            ++lostCnt;
            trail.clear();
        }

        if (detected) drawArmor(frame, det);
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
        }

        ostringstream hud;
        hud << fixed << setprecision(1)
            << "#" << frameIdx << " [" << stateName(tr.state) << "] ";
        if (tr.state != TrackState::LOST) {
            hud << "v=" << tr.distanceMm << "mm th=" << tr.thetaDeg << "deg";
        } else {
            hud << "no target";
        }
        rectangle(frame, Point(0, 0), Point(frame.cols, 28), Scalar(0, 0, 0), FILLED);
        putText(frame, hud.str(), Point(8, 20),
                FONT_HERSHEY_SIMPLEX, 0.55, Scalar(0, 255, 255), 1, LINE_AA);

        bool shouldPrint = !isCamera || (t1 >= nextPrint);
        if (shouldPrint) {
            nextPrint = t1 + chrono::milliseconds(200);
            cout << fixed << setprecision(2)
                 << "frame=" << setw(3) << frameIdx
                 << " [" << stateName(tr.state) << "]";
            if (tr.state != TrackState::LOST) {
                cout << " v=" << setw(6) << tr.distanceMm << "mm"
                     << " theta=" << setw(6) << tr.thetaDeg << "deg";
                if (detected) {
                    cout << " (raw: " << det.distanceMm << "mm, " << det.thetaDeg << "deg)";
                } else {
                    cout << " (predicted)";
                }
            } else {
                cout << " target lost";
            }
            cout << endl;
        }

        if (isCamera) {
            if (t1 >= nextPreview) {
                nextPreview = t1 + chrono::milliseconds(100);
                imwrite("debug/preview/next.jpg", frame, {IMWRITE_JPEG_QUALITY, 90});
                rename("debug/preview/next.jpg", "debug/preview/live.jpg");
            }
        } else if (writer.isOpened()) {
            writer.write(frame);
        }
    }

    if (frameIdx > 0) {
        double avgMs = totalProcMs / frameIdx;
        cout << fixed << setprecision(2)
             << "总帧数: " << frameIdx
             << " | TRACK: " << trackCnt
             << " | PRED: " << predCnt
             << " | LOST: " << lostCnt
             << " | 平均耗时: " << avgMs << " ms/帧 (~" << (1000.0 / max(avgMs, 0.01)) << " FPS)"
             << endl;
    }
    return 0;
}
