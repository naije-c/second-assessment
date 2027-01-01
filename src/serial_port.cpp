#include "serial_port.hpp"
#include <chrono>
#include <cerrno>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

using namespace std;

namespace {

speed_t toBaudConst(int baudrate) {
    switch (baudrate) {
        case 9600: return B9600;
        case 19200: return B19200;
        case 38400: return B38400;
        case 57600: return B57600;
        case 115200: return B115200;
        case 230400: return B230400;
        case 460800: return B460800;
        case 921600: return B921600;
        case 1000000: return B1000000;
        case 2000000: return B2000000;
        default: return B0;
    }
}

} // namespace

SerialPort::~SerialPort() {
    close();
}

bool SerialPort::open(const string& device, int baudrate) {
    close();

    speed_t baud = toBaudConst(baudrate);
    if (baud == B0) return false;

    // 非阻塞打开，避免无载波或无数据时卡死在 open/read
    fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) return false;

    struct termios t{};
    if (tcgetattr(fd_, &t) != 0) {
        close();
        return false;
    }

    // 原始二进制模式：8 数据位、无校验、1 停止位、无软件/硬件流控
    t.c_iflag = 0;
    t.c_oflag = 0;
    t.c_lflag = 0;
    t.c_cflag = CS8 | CLOCAL | CREAD;
    cfsetispeed(&t, baud);
    cfsetospeed(&t, baud);
    t.c_cc[VMIN] = 0;
    t.c_cc[VTIME] = 0;

    if (tcsetattr(fd_, TCSANOW, &t) != 0) {
        close();
        return false;
    }

    tcflush(fd_, TCIOFLUSH);
    parser_.reset();
    rxPos_ = 0;
    rxLen_ = 0;
    return true;
}

void SerialPort::close() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    parser_.reset();
    rxPos_ = 0;
    rxLen_ = 0;
}

void SerialPort::flushInput() {
    if (fd_ >= 0) {
        tcflush(fd_, TCIFLUSH);
    }
    parser_.reset();
    rxPos_ = 0;
    rxLen_ = 0;
}

bool SerialPort::sendFrame(uint8_t cmd, const uint8_t* payload, uint8_t len) {
    if (fd_ < 0) return false;

    uint8_t frame[proto::MAX_FRAME];
    size_t total = proto::packFrame(cmd, payload, len, frame);
    if (total == 0) return false;

    // 非阻塞模式下可能出现部分写入，循环直到整帧写完或超时
    size_t sent = 0;
    auto deadline = chrono::steady_clock::now() + chrono::milliseconds(50);
    while (sent < total) {
        ssize_t n = ::write(fd_, frame + sent, total - sent);
        if (n > 0) {
            sent += static_cast<size_t>(n);
        } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
            if (chrono::steady_clock::now() >= deadline) return false;
            usleep(200);
        } else {
            return false;
        }
    }
    return true;
}

bool SerialPort::recvFrame(proto::Frame& out, int timeoutMs) {
    if (fd_ < 0) return false;

    auto deadline = chrono::steady_clock::now() + chrono::milliseconds(timeoutMs);
    while (true) {
        // 先消化上次 read 留在内部缓存里的字节，防止连包时漏帧
        while (rxPos_ < rxLen_) {
            if (parser_.feed(rxBuf_[rxPos_++], out)) {
                return true;
            }
        }

        if (chrono::steady_clock::now() >= deadline) {
            return false;
        }

        ssize_t n = ::read(fd_, rxBuf_, sizeof(rxBuf_));
        if (n > 0) {
            rxPos_ = 0;
            rxLen_ = static_cast<size_t>(n);
            continue;
        }
        if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
            return false;
        }
        usleep(200);
    }
}
