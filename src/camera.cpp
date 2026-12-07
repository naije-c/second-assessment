#include <opencv2/opencv.hpp>
#include <chrono>
#include <cstdio>
#include <iostream>

using namespace std;
using namespace cv;
int main(int argc, char** argv) {
    
    const char* device = (argc >= 2) ? argv[1] : "/dev/video0";
    VideoCapture cap(device, CAP_V4L2);
    if (!cap.isOpened()) {
        cerr << "打开摄像头失败：" << device << endl;
        return 1;
    }

    Mat frame;
    bool flag = true;
    auto nextPreview = chrono::steady_clock::now();

    while (cap.read(frame)) {

        if(flag) {
            cout << "frame: " << frame.cols << "x" << frame.rows << endl;
            flag = false;
        }

        auto now = chrono::steady_clock::now();
        if (now < nextPreview) continue;
        nextPreview = now + chrono::milliseconds(100);

        imwrite("debug/preview/next.jpg", frame, {IMWRITE_JPEG_QUALITY, 95});
        rename("debug/preview/next.jpg", "debug/preview/live.jpg");
    }

    return 0;
}