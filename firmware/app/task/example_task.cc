// GM6020 电机控制与串口自动瞄准任务

#include "aim_cmd.hpp"
#include "bsp/time.h"
#include "bsp/uart.h"
#include "controller/pid.h"
#include "dsp/fast_math_functions.h"
#include "motor/dji.h"
#include "utils/os.h"
#include "utils/vofa.h"

#include <algorithm>
#include <cmath>

motor::dji Motor("Motor", motor::dji::GM6020, {
                  .id = 4,
                  .port = E_CAN_2,
                  .mode = motor::dji::CURRENT
              }, 100);

// 串级 PID 参数（控制周期 10ms）
controller::pid Motor_pid_speed(300.0f, 1.0f, 0.0f, 12000.0f, 25000.0f);
controller::pid Motor_pid_angle(30.0f, 0.0f, 2.0f, 12000.0f, 30.0f);

// 控制模式与安全限幅参数
static constexpr bool USE_SERIAL_AIM = true; // true: 串口瞄准，false: 固定角度测试
static constexpr float B2_TEST_ANGLE = 1.0f; // 固定角度测试目标角（弧度）
static constexpr float MOTOR_DIR = 1.0f; // 电机转向符号（+1 或 -1）
static constexpr float MAX_SWING_RAD = 75.0f * PI / 180.0f; // 相对零点最大摆角限位（±75°）
static constexpr uint32_t CMD_TIMEOUT_MS = 500; // 串口指令超时阈值（ms）

// 把任意弧度归一化到 [0, 2*PI)，与 6020 单圈编码器角度范围一致
static float wrap_0_2pi(float rad) {
    constexpr float TWO_PI = 2.0f * PI;
    while (rad < 0.0f) rad += TWO_PI;
    while (rad >= TWO_PI) rad -= TWO_PI;
    return rad;
}

// 在 [-PI, PI] 内选择到目标角的最短路径
static float shortest_arc_target(float current, float target) {
    const float error = target - current;
    if (error > PI) return target - 2.0f * PI;
    if (error < -PI) return target + 2.0f * PI;
    return target;
}

[[noreturn]] void example_task(void *args) {
    (void)args;

    Motor.init();

    bool zero_locked = false;
    float zero_angle = 0.0f;
    float target_angle = B2_TEST_ANGLE;

    for (;;) {
        const auto fb = Motor.state();

        // 未收到 6020 首帧 CAN 反馈前不发力
        if (fb.timestamp == 0) {
            Motor.update(0.0f);
            os::task::sleep(10);
            continue;
        }

        // 上电首次收到电机反馈，锁定当前编码器角作为初始零点
        if (!zero_locked) {
            zero_angle = fb.angle;
            target_angle = zero_angle;
            zero_locked = true;
        }

        if (USE_SERIAL_AIM) {
            AimCommand cmd;
            get_aim_cmd(cmd);
            const uint32_t now = bsp_time_get_ms();
            const bool fresh = (cmd.timestamp_ms != 0) && (now - cmd.timestamp_ms <= CMD_TIMEOUT_MS);

            // 收到有效且未超时的目标角时更新目标；丢目标或超时则保持原地不动
            if (fresh && cmd.valid && std::isfinite(cmd.target_rad)) {
                const float clamped = std::clamp(cmd.target_rad, -MAX_SWING_RAD, MAX_SWING_RAD);
                target_angle = wrap_0_2pi(zero_angle + MOTOR_DIR * clamped);
            }
        } else {
            target_angle = B2_TEST_ANGLE;
        }

        // VOFA 调试输出（使用 E_UART_10）
        vofa::send(E_UART_10,
            fb.angle,
            target_angle,
            fb.speed,
            static_cast<float>(Motor.output)
        );

        const float angle_target = shortest_arc_target(fb.angle, target_angle); // 优劣弧判断
        const float target_speed = Motor_pid_angle.update(fb.angle, angle_target); // 位置环
        const float current_cmd = Motor_pid_speed.update(fb.speed, target_speed); // 速度环
        Motor.update(current_cmd);

        os::task::sleep(10);
    }
}
