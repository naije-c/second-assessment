#pragma once

#include "protocol.hpp"
#include <cstdint>
#include <string>

// Linux 串口封装（基于 POSIX termios，raw 模式 8N1）
class SerialPort {
public:
    // 通过禁止拷贝，既不复制对象，又保证始终只有一个对象负责开关串口
    // 防止两个对象同时调用串口句柄
    // 其他函数要传只能传引用不能复制
    SerialPort() = default;
    ~SerialPort();

    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    // 打开串口设备并设置波特率（默认 115200）
    bool open(const std::string& device, int baudrate = 115200);
    void close();
    bool isOpen() const { return fd_ >= 0; }

    // 清空内核接收缓冲与内部解析缓存，防止上一帧超时残留串位
    void flushInput();

    // 按 protocol.hpp 格式打包并发送一帧
    bool sendFrame(uint8_t cmd, const uint8_t* payload, uint8_t len);

    // 在 timeoutMs 毫秒内等待并解析出一帧完整数据包
    bool recvFrame(proto::Frame& out, int timeoutMs = 100);

private:
    int fd_ = -1;
    proto::FrameParser parser_;
    uint8_t rxBuf_[128] = {};
    size_t rxPos_ = 0;
    size_t rxLen_ = 0;
};
