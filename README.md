# 视觉测距与自动瞄准系统

RoboMaster 算法组第二阶段考核项目，使用 C++17、CMake 和 OpenCV 4 开发，运行于 Ubuntu 24.04 无头环境。

上位机通过单目摄像头识别右侧固定二维码和左侧蓝色灯条小装甲板，跟踪移动装甲板并解算间距 `l` 与以二维码为顶点的夹角 `φ`；后续对接达妙 MC-02 开发板驱动 6020 云台电机使箭头指向装甲板中心。

## 目标参数与假设

- 装甲板位于二维码左侧，灯条为蓝色，视野中无干扰目标；
- 相机、二维码与装甲板中心在同一水平面且保持竖直；
- 相机与二维码固定不动，仅装甲板可移动。

| 目标 | 参数 | 数值 |
| --- | --- | --- |
| 二维码 | 外框边长 | `70 mm × 70 mm` |
| 小装甲板 | 灯条外侧跨度 / 中心距 | `127 mm` / `119 mm` |
| 小装甲板 | 单侧灯条尺寸（长 × 宽） | `40 mm × 8 mm` |

## 依赖环境

- Ubuntu 24.04 LTS（无图形界面，无 `imshow` 依赖）
- GCC / G++ 13+（C++17）
- CMake 3.16+
- OpenCV 4（`core`、`imgcodecs`、`imgproc`、`calib3d`、`videoio`、`objdetect`、`video`）

## 目录结构

```text
.
├── CMakeLists.txt
├── README.md
├── include/
│   ├── qr_detector.hpp       # 二维码检测与 PnP 接口
│   ├── armor_detector.hpp    # 蓝灯条小装甲板检测与 PnP 接口
│   ├── armor_tracker.hpp     # 6 维匀速卡尔曼跟踪器接口
│   └── geometry.hpp          # 水平面 l、φ 几何解算
└── src/
    ├── qr_detector.cpp       # 二维码检测模块
    ├── armor_detector.cpp    # 装甲板检测模块
    ├── armor_tracker.cpp     # 卡尔曼跟踪模块
    ├── vision_main.cpp       # A.6 整合视觉主程序（实时摄像头）
    ├── calibrate.cpp         # A.2 离线棋盘格标定工具
    ├── camera.cpp            # A.1 独立验证：采帧与无头预览
    ├── qr_pose.cpp           # A.3 独立验证：单张图二维码测距测角
    ├── armor_pose.cpp        # A.4 独立验证：单张图装甲板测距测角
    └── armor_track.cpp       # A.5 独立验证：移动装甲板跟踪
```

运行时生成的本地文件（已在 `.gitignore` 中忽略，不纳入仓库）：

- `config/camera.yml`：由 `build/calibrate` 生成的实机相机内参；
- `debug/`：调试标注图、无头预览图（`debug/preview/live.jpg`）及测试素材；
- `build/`：CMake 构建目录。

## 编译构建

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build -j"$(nproc)"
```

Release 构建：

```bash
cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release
cmake --build build-release -j"$(nproc)"
```

## 运行方式

所有命令在仓库根目录执行。

### 视觉联合主程序（A.6）

运行前需先由 `build/calibrate` 生成 `config/camera.yml`。程序直接通过 V4L2 读取摄像头（默认 `/dev/video0`）：

```bash
./build/vision_main              # 默认 /dev/video0
./build/vision_main /dev/video2  # 指定摄像头设备
```

- 前 10 次有效识别二维码取平均并锁存（过滤异常跳变帧），之后专注跟踪左侧移动装甲板；
- 终端按 5 Hz 输出 `[TRACK/PRED/LOST] l=...mm phi=...deg`；
- 每 100 ms 原子写入 `debug/preview/live.jpg`，可通过 `python3 -m http.server 8765 --bind 127.0.0.1 --directory debug/preview` 在浏览器查看。

### 离线标定工具（A.2）

```bash
./build/calibrate debug/chessboard 9 6 25
```

生成 `config/camera.yml`（标定后不再调整焦距与分辨率）。

### 各阶段独立验证程序

```bash
./build/camera /dev/video0
./build/qr_pose debug/qr-test.jpg 70
./build/armor_pose debug/armor-test-ai.jpg
./build/armor_track debug/armor-move-sim.mp4 debug/armor-track-out.mp4
```

## 任务进度

- [x] A.1 摄像头采集与无头预览
- [x] A.2 相机标定（`640×480`，重投影误差 `0.386 px`）
- [x] A.3 静态二维码检测与 PnP 位姿解算
- [x] A.4 静态蓝色灯条小装甲板检测与位姿解算
- [x] A.5 移动装甲板卡尔曼跟踪
- [x] A.6 二维码与移动装甲板联合解算 `l`、`φ`
- [ ] B.1 上位机与达妙 MC-02 串口通信
- [ ] B.2 6020 云台电机角度控制
- [ ] B.3 静态开环瞄准
- [ ] B.4 PID 闭环动态瞄准
- [ ] C.1 外部配置文件支持
- [x] C.2 Ubuntu 无头环境运行
- [ ] C.3 分级日志输出
- [ ] D.1 systemd 开机自启与日志管理
- [ ] D.2 快速部署打包

## 安全提示

进行 6020 云台电机上电和闭环调参测试时，需确认支架固定牢靠且有熟悉硬件的人员在场。
