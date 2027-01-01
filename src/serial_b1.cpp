#include "protocol.hpp"
#include "serial_port.hpp"
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <string>

using namespace std;

// 发送一组 3 个 float，等待开发板返回乘积并比对误差
static bool runOnce(SerialPort& sp, float a, float b, float c) {
    uint8_t payload[12];
    proto::packFloat(payload + 0, a);
    proto::packFloat(payload + 4, b);
    proto::packFloat(payload + 8, c);

    // 发前清残留，避免上一轮超时延迟到达的包错位
    sp.flushInput();

    auto t0 = chrono::steady_clock::now();
    if (!sp.sendFrame(proto::CMD_MUL_REQ, payload, 12)) {
        cerr << "发送失败" << endl;
        return false;
    }

    proto::Frame res;
    if (!sp.recvFrame(res, 200)) {
        cerr << "接收超时（200 ms 内未收到回包）" << endl;
        return false;
    }
    auto t1 = chrono::steady_clock::now();
    double rttMs = chrono::duration<double, milli>(t1 - t0).count();

    // CMD_MUL_RES 在这里表示是 B1 中返回乘积
    if (res.cmd != proto::CMD_MUL_RES || res.len != 4) {
        cerr << "回包格式不符：cmd=0x" << hex << (int)res.cmd
             << dec << " len=" << (int)res.len << endl;
        return false;
    }

    float got = proto::unpackFloat(res.payload);
    float expected = a * b * c;
    float diff = fabsf(got - expected);
    float tol = max(1e-5f, fabsf(expected) * 1e-5f);
    bool pass = (diff <= tol);

    cout << fixed << setprecision(6)
         << "发送: (" << a << ", " << b << ", " << c << ")"
         << " | 期望: " << expected
         << " | 实收: " << got
         << " | 误差: " << diff
         << " | 耗时: " << setprecision(2) << rttMs << " ms"
         << " [" << (pass ? "OK" : "FAIL") << "]" << endl;
    return pass;
}

int main(int argc, char** argv) {
    if (argc != 5) {
        cerr << "参数不足，用法: " << argv[0] << " <串口设备> <a> <b> <c>" << endl;
        return 1;
    }

    string device = argv[1];
    float a = 0.0f, b = 0.0f, c = 0.0f;
    try {
        a = stof(argv[2]);
        b = stof(argv[3]);
        c = stof(argv[4]);
    } catch (...) {
        cerr << "输入参数不是有效的浮点数" << endl;
        return 1;
    }

    SerialPort sp;
    if (!sp.open(device, 115200)) {
        cerr << "打开串口失败：" << device << endl;
        return 1;
    }

    return runOnce(sp, a, b, c) ? 0 : 2;
}
