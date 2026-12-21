# 视觉测距与自动瞄准系统

RoboMaster 算法组第二阶段考核项目，基于 **C++17 + CMake + OpenCV 4** 构建，面向 **Ubuntu 24.04 无头环境**开发。

系统用于从单目摄像头画面中识别固定在 6020 云台电机上的二维码与左侧蓝色灯条小装甲板，解算两者间距 `l` 与以二维码为顶点的夹角 `φ`，并配合达妙 MC-02 开发板驱动云台箭头实时指向装甲板中心。

---

## 物理尺寸与场景约束

- 装甲板始终位于二维码左侧，灯条为蓝色，视野内无干扰目标；
- 相机、二维码与装甲板中心处于同一水平面并保持竖直；
- 相机与二维码位置固定，仅装甲板可能发生移动。

| 目标 | 参数 | 数值 |
| --- | --- | --- |
| 二维码 | 外框边长 | `70 mm × 70 mm` |
| 小装甲板 | 两侧灯条外侧跨度 | `127 mm` |
| 小装甲板 | 单侧灯条尺寸（长 × 宽） | `40 mm × 8 mm` |

---

## 环境依赖

- **系统**：Ubuntu 24.04 LTS（无图形界面）
- **编译器**：GCC / G++ 13+（C++17）
- **构建工具**：CMake 3.16+
- **依赖库**：OpenCV 4（`core`、`imgcodecs`、`imgproc`、`calib3d`、`videoio`、`objdetect`）
- **硬件调试工具**：`v4l-utils`（`v4l2-ctl`）、Python 3（仅用于本地静态图预览）

---

## 目录结构

```text
.
├── CMakeLists.txt
├── README.md
├── src/
│   ├── camera.cpp          # A.1 摄像头 V4L2 连续采帧与无头预览输出
│   ├── calibrate.cpp       # A.2 棋盘格相机标定与内参导出
│   ├── qr_pose.cpp         # A.3 二维码检测与 PnP 位姿解算
│   └── armor_pose.cpp      # A.4 蓝色灯条识别与小装甲板静态测距测角
├── include/                # 公共头文件
├── config/                 # 运行期配置文件（camera.yml 等）
├── tests/                  # 单元测试与验证数据
├── debug/                  # 调试产物（不纳入 Git）
│   ├── preview/            # A.1 实时预览图与网页
│   └── chessboard/         # A.2 标定用棋盘格实拍图
└── build/                  # 编译产物（不纳入 Git）
```

---

## 编译构建

Debug 构建：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build -j"$(nproc)"
```

Release 构建：

```bash
cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release
cmake --build build-release -j"$(nproc)"
```

构建完成后在 `build/` 下生成 `camera`、`calibrate`、`qr_pose` 与 `armor_pose` 四个可执行文件。

---

## 使用说明

所有命令均在仓库根目录执行。

### 1. A.1 摄像头采集与无头预览（`camera`）

先确保输出目录存在并启动采帧程序（不传参数时默认打开 `/dev/video0`）：

```bash
mkdir -p debug/preview
./build/camera              # 默认 /dev/video0
./build/camera /dev/video2  # 或显式指定设备节点
```

- 程序通过 `cv::CAP_V4L2` 持续读取最新帧，首帧在终端输出真实分辨率 `frame: 宽x高`；
- 每 `100 ms` 将当前帧写入 `debug/preview/next.jpg`（JPEG 质量 95）并原子重命名为 `debug/preview/live.jpg`，避免读到残缺图片。

在无头环境下查看实时画面（另开终端）：

```bash
python3 -m http.server 8765 --bind 127.0.0.1 --directory debug/preview
```

通过 SSH 或 VS Code 转发 `8765` 端口后，在浏览器访问 `http://127.0.0.1:8765/` 即可查看实时画面。

### 2. A.2 相机标定（`calibrate`）

使用与后续测距**同一台相机、同一分辨率与固定焦距**，将平贴在硬板上的棋盘格多角度实拍图放入 `debug/chessboard/` 后运行：

```bash
./build/calibrate <图片目录> <内角点列数> <内角点行数> <格边长mm> [输出YAML路径]
```

示例（9×6 内角点、每格 25 mm，默认输出至 `config/camera.yml`）：

```bash
./build/calibrate debug/chessboard 9 6 25
```

- 程序遍历目录下所有 `.jpg` 图像，亚像素细化棋盘格内角点后调用 `cv::calibrateCamera`；
- 终端打印重投影均方根误差（px）、相机内参矩阵与畸变系数，并写出 `config/camera.yml`。

> **注意**：标定完成后不得再调整相机焦距或分辨率，否则需重新标定。

### 3. A.3 二维码检测与 PnP 测距测角（`qr_pose`）

依赖 A.2 生成的 `config/camera.yml`，对单张静态图或实时预览图解算二维码相对相机的距离 `q`、方位角 `theta` 与倾角 `alpha`：

```bash
./build/qr_pose [图片路径] [二维码边长mm]
```

示例：

```bash
./build/qr_pose                           # 默认读取 debug/preview/live.jpg，边长 70.0 mm
./build/qr_pose debug/qr-test.jpg 70      # 指定静态图与实测边长
```

- 使用 `cv::QRCodeDetector` 定位 4 个外角点并统一为顺时针顺序，结合 `cv::SOLVEPNP_IPPE_SQUARE` 求解位姿；
- 终端输出 `q`（mm）、`theta`（deg）、`alpha`（deg），并在 `debug/qr-corners.jpg` 保存带绿色外框与角点编号的调试图。

### 4. A.4 小装甲板蓝色灯条识别与测距测角（`armor_pose`）

依赖 A.2 生成的 `config/camera.yml`，从输入图像中提取蓝色灯条、配对左右灯条中轴线 4 个端点，调用 `cv::SOLVEPNP_IPPE` 解算小装甲板相对相机的距离 `v`、水平方位角 `theta` 与倾角 `alpha`：

```bash
./build/armor_pose [图片路径] [两灯条中心距mm] [灯条高mm]
```

示例：

```bash
./build/armor_pose                           # 默认读取 debug/preview/live.jpg，尺寸 119 × 40 mm
./build/armor_pose debug/armor-test-ai.jpg   # 指定静态测试图
```

- 采用通道相减 `B - R` 阈值分割与闭运算提取蓝色灯条（外轮廓提取抗过曝白芯），通过 `cv::minAreaRect` 短边中点求灯条上下端点；
- 终端输出 `v`（mm）、`theta`（deg）、`alpha`（deg），并在 `debug/armor-corners.jpg` 保存带绿框、角点编号与中心黄点的调试图。

---

## 任务进度

### A. 视觉模块
- [x] **A.1** OpenCV 读取摄像头视频流与无头实时预览
- [x] **A.2** 相机实机标定与内参导出（`640×480`，重投影误差 `0.386 px`）
- [x] **A.3** 静态二维码检测与 PnP 位姿解算（`q`、`θ`、`α`）
- [x] **A.4** 蓝色灯条识别与小装甲板静态测距测角
- [ ] **A.5** 移动装甲板实时跟踪
- [ ] **A.6** 二维码与装甲板联合识别，解算 `l` 与 `φ`

### B. 嵌入式与电机控制
- [ ] **B.1** 基于 `trobot` 实现上位机与达妙 MC-02 串口通信
- [ ] **B.2** 6020 云台电机角度控制调试
- [ ] **B.3** 视觉与下位机联调，开环指向装甲板中心
- [ ] **B.4** 引入 PID 闭环控制，实现动态目标跟踪指向

### C. 工程化与部署
- [ ] **C.1** 识别与控制参数外置为配置文件
- [x] **C.2** 面向 Ubuntu 无头环境开发，无图形界面依赖
- [ ] **C.3** 分级日志输出（`info` / `error`）
- [ ] **D.1** `systemd` 开机自启与日志管理
- [ ] **D.2** `.AppImage` / `.deb` 快速部署打包

---

## 安全提示

进行 6020 云台电机上电与闭环调参测试时，务必确保机械结构固定牢靠，并有熟悉相关硬件的人员在场，切勿在无人看管状态下运行电机。
