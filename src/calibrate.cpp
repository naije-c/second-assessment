#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

int main(int argc, char **argv) {
    const cv::CommandLineParser args(argc, argv,
        "{@dir  | <none>            |}"
        "{@cols | <none>            |}"
        "{@rows | <none>            |}"
        "{@cell | <none>            |}"
        "{@out  | config/camera.yml |}");
    const std::string dir = args.get<std::string>(0);
    const cv::Size bs(args.get<int>(1), args.get<int>(2));
    const float cell = args.get<double>(3);
    const std::filesystem::path out = args.get<std::string>(4);

    // 棋盘内角点按行生成，格边长用毫米。棋盘平面设为 Z = 0。
    std::vector<cv::Point3f> obj;
    for (int y = 0; y < bs.height; ++y) {
        for (int x = 0; x < bs.width; ++x) {
            obj.emplace_back(x * cell, y * cell, 0.0f);
        }
    }

    std::vector<cv::String> files;
    cv::glob(dir + "/*.jpg", files);
    std::vector<std::vector<cv::Point3f>> objpts;
    std::vector<std::vector<cv::Point2f>> imgpts;
    cv::Mat gray;
    std::vector<cv::Point2f> pts;

    for (const auto &file : files) {
        const cv::Mat img = cv::imread(file, cv::IMREAD_COLOR);
        cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
        const bool found = cv::findChessboardCorners(gray, bs, pts,
            cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_FAST_CHECK | cv::CALIB_CB_NORMALIZE_IMAGE);
        if (found) {
            // 先细化像素角点，再把这张图的二维点和棋盘三维点成对保存。
            cv::cornerSubPix(gray, pts, cv::Size(11, 11), cv::Size(-1, -1),
                cv::TermCriteria(cv::TermCriteria::EPS | cv::TermCriteria::COUNT, 30, 0.1));
            imgpts.push_back(pts);
            objpts.push_back(obj);
        }
    }

    // 多张图共用一组内参和畸变系数，RMS 表示像素重投影误差。
    cv::Mat k, dist;
    std::vector<cv::Mat> rvecs, tvecs;
    const double rms = cv::calibrateCamera(objpts, imgpts, gray.size(), k, dist, rvecs, tvecs);
    std::cout << "重投影均方根误差 " << rms << " px\n"
              << "相机内参矩阵\n" << k << '\n'
              << "畸变系数\n" << dist << '\n';

    // 保存相机参数和标定图像尺寸，供 A.3 读取。
    std::filesystem::create_directories(std::filesystem::absolute(out).parent_path());
    cv::FileStorage yaml(out.string(), cv::FileStorage::WRITE | cv::FileStorage::FORMAT_YAML);
    yaml << "image_width" << gray.cols << "image_height" << gray.rows
         << "board_cols" << bs.width << "board_rows" << bs.height << "square_mm" << cell
         << "camera_matrix" << k << "dist_coeffs" << dist << "rms_px" << rms;
    return 0;
}
