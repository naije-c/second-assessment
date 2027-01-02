#pragma once

#include <cstdint>

// 上位机通过 CMD_AIM (0x02) 下发的最新瞄准指令
struct AimCommand {
    bool valid = false;
    float target_rad = 0.0f;
    float dist_mm = 0.0f;
    uint32_t timestamp_ms = 0;
};

// 从串口任务临界区安全读取最新瞄准指令
void get_aim_cmd(AimCommand &out);
