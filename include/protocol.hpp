#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

// 上下位机共用的二进制串口协议（无平台依赖，DM-02 可直接复用）
// 帧结构：[0xAA][0x55][cmd][len][payload (len 字节)][xor][0x0D][0x0A]
namespace proto {

static_assert(sizeof(float) == 4, "float 必须为 4 字节 IEEE-754");

constexpr uint8_t HEAD1 = 0xAA;
constexpr uint8_t HEAD2 = 0x55;
constexpr uint8_t TAIL1 = 0x0D;
constexpr uint8_t TAIL2 = 0x0A;

constexpr uint8_t MAX_PAYLOAD = 32;
constexpr size_t FRAME_OVERHEAD = 7; // 帧头2 + cmd1 + len1 + xor1 + 帧尾2
constexpr size_t MAX_FRAME = MAX_PAYLOAD + FRAME_OVERHEAD;

// 命令字定义
constexpr uint8_t CMD_MUL_REQ = 0x01; // B.1 上位机 -> DM-02：3 个 float（12 字节）
constexpr uint8_t CMD_MUL_RES = 0x81; // B.1 DM-02 -> 上位机：1 个 float 乘积（4 字节）
constexpr uint8_t CMD_AIM = 0x02;     // B.3/B.4 上位机 -> DM-02：valid(1B) + targetRad(4B) + distMm(4B)

struct Frame {
    uint8_t cmd = 0;
    uint8_t len = 0;
    uint8_t payload[MAX_PAYLOAD] = {};
};

// 安全读写小端 float，避免指针强转带来的未对齐访问问题
inline void packFloat(uint8_t* dst, float val) {
    std::memcpy(dst, &val, sizeof(float));
}

inline float unpackFloat(const uint8_t* src) {
    float val = 0.0f;
    std::memcpy(&val, src, sizeof(float));
    return val;
}

// 异或校验：覆盖 cmd、len 和全部 payload 字节
inline uint8_t calcXor(uint8_t cmd, uint8_t len, const uint8_t* payload) {
    uint8_t x = cmd ^ len;
    for (uint8_t i = 0; i < len; ++i) {
        x ^= payload[i];
    }
    return x;
}

// 打包完整帧到 outBuf（调用方需保证 outBuf 至少有 MAX_FRAME 字节），返回总长度
inline size_t packFrame(uint8_t cmd, const uint8_t* payload, uint8_t len, uint8_t* outBuf) {
    if (len > MAX_PAYLOAD) return 0;
    if (len > 0 && payload == nullptr) return 0;

    outBuf[0] = HEAD1;
    outBuf[1] = HEAD2;
    outBuf[2] = cmd;
    outBuf[3] = len;
    if (len > 0) {
        std::memcpy(outBuf + 4, payload, len);
    }
    outBuf[4 + len] = calcXor(cmd, len, payload);
    outBuf[5 + len] = TAIL1;
    outBuf[6 + len] = TAIL2;
    return FRAME_OVERHEAD + len;
}

// 逐字节解包状态机：按 len 定长读取，payload 中出现 AA/55/0D/0A 不会误切帧
class FrameParser {
public:
    void reset() {
        step_ = Step::WAIT_H1;
        idx_ = 0;
        xor_ = 0;
    }

    // 喂入 1 个字节，若刚好拼出校验和帧尾都正确的完整帧则返回 true，结果写入 out
    bool feed(uint8_t b, Frame& out) {
        switch (step_) {
            case Step::WAIT_H1:
                if (b == HEAD1) step_ = Step::WAIT_H2;
                break;

            case Step::WAIT_H2:
                if (b == HEAD2) {
                    step_ = Step::WAIT_CMD;
                } else {
                    restart(b);
                }
                break;

            case Step::WAIT_CMD:
                cur_.cmd = b;
                xor_ = b;
                step_ = Step::WAIT_LEN;
                break;

            case Step::WAIT_LEN:
                if (b > MAX_PAYLOAD) {
                    restart(b);
                } else {
                    cur_.len = b;
                    xor_ ^= b;
                    idx_ = 0;
                    step_ = (b == 0) ? Step::WAIT_XOR : Step::READ_PAYLOAD;
                }
                break;

            case Step::READ_PAYLOAD:
                cur_.payload[idx_++] = b;
                xor_ ^= b;
                if (idx_ == cur_.len) {
                    step_ = Step::WAIT_XOR;
                }
                break;

            case Step::WAIT_XOR:
                if (b == xor_) {
                    step_ = Step::WAIT_T1;
                } else {
                    restart(b);
                }
                break;

            case Step::WAIT_T1:
                if (b == TAIL1) {
                    step_ = Step::WAIT_T2;
                } else {
                    restart(b);
                }
                break;

            case Step::WAIT_T2:
                if (b == TAIL2) {
                    out = cur_;
                    step_ = Step::WAIT_H1;
                    return true;
                }
                restart(b);
                break;
        }
        return false;
    }

private:
    enum class Step {
        WAIT_H1,
        WAIT_H2,
        WAIT_CMD,
        WAIT_LEN,
        READ_PAYLOAD,
        WAIT_XOR,
        WAIT_T1,
        WAIT_T2
    };

    // 任意一步出错时回到起点；若当前字节正好是 0xAA，直接当作新帧头第 1 字节
    void restart(uint8_t b) {
        step_ = (b == HEAD1) ? Step::WAIT_H2 : Step::WAIT_H1;
        idx_ = 0;
        xor_ = 0;
    }

    Step step_ = Step::WAIT_H1;
    Frame cur_;
    uint8_t idx_ = 0;
    uint8_t xor_ = 0;
};

} // namespace proto
