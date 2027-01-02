# 视觉测距与自动瞄准系统

RoboMaster 算法组第二阶段考核项目，上位机使用 C++17、CMake 和 OpenCV 4 开发，运行于 Ubuntu 24.04 无头环境；下位机基于达妙 MC-02（DM-02）开发板与 `trobot` 框架驱动 GM6020 云台电机。

上位机从单目摄像头实时识别右侧固定二维码与左侧蓝色灯条小装甲板，跟踪移动装甲板并解算间距 `l`、夹角 `φ` 与水平目标偏航角 `Δψ`，通过串口发给 DM-02 驱动 6020 电机使箭头指向装甲板中心。

## 目标参数与假设

- 装甲板位于二维码左侧，灯条为蓝色，视野中无干扰目标；
- 相机、二维码与装甲板中心在同一水平面且保持竖直；
- 相机与二维码位置固定，仅装甲板可移动。

| 目标 | 参数 | 数值 |
| --- | --- | --- |
| 二维码 | 外框边长 | `70 mm × 70 mm` |
| 小装甲板 | 灯条外侧跨度 / 中心距 | `127 mm` / `119 mm` |
| 小装甲板 | 单侧灯条尺寸（长 × 宽） | `40 mm × 8 mm` |

## 依赖环境

- 上位机：Ubuntu 24.04 LTS（无图形界面，无 `imshow` 依赖）、GCC 13+（C++17）、CMake 3.16+、OpenCV 4
- 下位机：达妙 MC-02（STM32H723）、`trobot`（基于 `lucky-6/6020-angle`）、`arm-none-eabi-gcc`、OpenOCD

## 目录结构

```text
.
├── CMakeLists.txt
├── README.md
├── include/
│   ├── qr_detector.hpp           # 二维码检测与 PnP 接口
│   ├── armor_detector.hpp        # 蓝灯条小装甲板检测与 PnP 接口
│   ├── armor_tracker.hpp         # 6 维匀速卡尔曼跟踪器接口
│   ├── geometry.hpp              # 水平面 l、φ 与目标偏航角 Δψ 解算
│   ├── protocol.hpp              # 上下位机共用二进制串口协议与状态机
│   └── serial_port.hpp           # Linux termios 串口封装接口
├── src/
│   ├── qr_detector.cpp           # 二维码检测模块
│   ├── armor_detector.cpp        # 装甲板检测模块
│   ├── armor_tracker.cpp         # 卡尔曼跟踪模块
│   ├── serial_port.cpp           # Linux 串口封装实现
│   ├── vision_main.cpp           # A.6 / B.3 / B.4 视觉与串口瞄准主程序
│   ├── serial_b1.cpp             # B.1 串口收发 3 个 float 测试程序
│   ├── calibrate.cpp             # A.2 离线棋盘格标定工具
│   ├── camera.cpp                # A.1 独立验证：采帧与无头预览
│   ├── qr_pose.cpp               # A.3 独立验证：单张图二维码测距测角
│   ├── armor_pose.cpp            # A.4 独立验证：单张图装甲板测距测角
│   └── armor_track.cpp           # A.5 独立验证：移动装甲板跟踪
└── firmware/
    └── app/
        ├── include/aim_cmd.hpp   # 下位机串口与电机任务间瞄准指令接口
        ├── main/main.cc          # trobot 启动入口（同时启动串口与电机任务）
        └── task/
            ├── serial_task.cc    # B.1 乘积回传 + B.3/B.4 瞄准帧接收任务
            └── example_task.cc   # B.2/B.3/B.4 GM6020 串级 PID 与自动瞄准任务
```

运行时生成的本地文件（已在 `.gitignore` 中忽略，不纳入仓库）：

- `config/camera.yml`：由 `build/calibrate` 生成的实机相机内参；
- `debug/`：调试标注图、无头预览图（`debug/preview/live.jpg`）及测试素材；
- `build/`：CMake 构建目录。

## 编译构建

### 上位机（Ubuntu）

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build -j"$(nproc)"
```

Release 构建：

```bash
cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release
cmake --build build-release -j"$(nproc)"
```

### 下位机（DM-02 / `trobot`）

基于 `lucky-6/6020-angle` 递归克隆并用 STM32CubeMX 生成底层代码（回滚 `STM32H723XG_FLASH.ld`）后，将本仓库 `include/protocol.hpp` 复制到 `app/include/protocol.hpp`，将 `firmware/app/` 下文件覆盖到工程对应目录，执行：

```bash
cmake --preset Debug
cmake --build --preset Debug
```

## 运行方式

所有命令在仓库根目录执行。

### 视觉与自动瞄准主程序（A.6 / B.3 / B.4）

运行前需先由 `build/calibrate` 生成 `config/camera.yml`。程序通过 V4L2 读取摄像头，串口参数可选：

```bash
./build/vision_main /dev/video0              # 纯视觉模式（A.6）
./build/vision_main /dev/video0 /dev/ttyS0   # 视觉 + 串口下发瞄准角（B.3 / B.4）
```

- 前 10 次有效识别二维码取平均并锁存（过滤异常跳变帧），锁存完成后向串口以最高 50 Hz 下发 `CMD_AIM`；
- 终端按 5 Hz 输出 `[TRACK/PRED/LOST] l=...mm phi=...deg yaw=...deg`；
- 每 100 ms 原子写入 `debug/preview/live.jpg`，可通过 `python3 -m http.server 8765 --bind 127.0.0.1 --directory debug/preview` 在浏览器查看。

### B.1 串口通信测试

```bash
./build/serial_b1 /dev/ttyS0 1.5 -2.0 3.5
```

向 DM-02 的 `E_UART_1`（115200 8N1）发送 3 个 `float`，等待开发板返回乘积并输出误差。

### 离线标定工具（A.2）与各阶段独立验证程序

```bash
./build/calibrate debug/chessboard 9 6 25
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
- [ ] B.1 上位机与达妙 MC-02 串口通信（代码已完成并过虚拟串口验证，待实板联调）
- [ ] B.2 6020 云台电机角度控制（代码已编通，待实验室上电调试）
- [ ] B.3 静态开环瞄准（上下位机代码已完成，待实机联调）
- [ ] B.4 PID 闭环动态瞄准（上下位机代码已完成，待实机调参）
- [ ] C.1 外部配置文件支持
- [x] C.2 Ubuntu 无头环境运行
- [ ] C.3 分级日志输出
- [ ] D.1 systemd 开机自启与日志管理
- [ ] D.2 快速部署打包

## 安全提示

进行 6020 云台电机上电和闭环调参测试时，需确认支架固定牢靠且有熟悉硬件的人员在场；首次通电先核对 CAN 口、电机 ID 与转向符号 `MOTOR_DIR`。
