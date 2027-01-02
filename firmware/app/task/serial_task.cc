#include "aim_cmd.hpp"
#include "protocol.hpp"
#include "bsp/sys.h"
#include "bsp/time.h"
#include "bsp/uart.h"
#include "utils/os.h"

namespace {

// 与上位机通信使用的板载串口和波特率（避开 example_task 使用的 E_UART_10）
constexpr bsp_uart_e HOST_UART = E_UART_1;
constexpr uint32_t HOST_BAUD = 115200;

struct MulRequest {
    float a;
    float b;
    float c;
    bool pending;
};

proto::FrameParser g_parser;
MulRequest g_mul_req = {0.0f, 0.0f, 0.0f, false};
AimCommand g_aim_cmd = {};

// UART RX DMA 空闲中断回调：运行在中断上下文，只做快速解包和拷贝，不做阻塞发送
void uart_rx_cb(bsp_uart_e device, const uint8_t *data, size_t len) {
    (void)device;
    proto::Frame frame;
    // 逐字节将接收到的数据传入
    for (size_t i = 0; i < len; ++i) {
        if (!g_parser.feed(data[i], frame)) continue;

        // 一旦确认完全接收数据，就解出三个 float
        // 把 pending 设为 true 表示已经获取了三个 float
        if (frame.cmd == proto::CMD_MUL_REQ && frame.len == 12) {
            g_mul_req.a = proto::unpackFloat(frame.payload + 0);
            g_mul_req.b = proto::unpackFloat(frame.payload + 4);
            g_mul_req.c = proto::unpackFloat(frame.payload + 8);
            g_mul_req.pending = true;
        } else if (frame.cmd == proto::CMD_AIM && frame.len == 9) {
            // B.3/B.4 瞄准帧：记录目标有效位、相对偏航角、间距和接收时刻
            g_aim_cmd.valid = (frame.payload[0] != 0);
            g_aim_cmd.target_rad = proto::unpackFloat(frame.payload + 1);
            g_aim_cmd.dist_mm = proto::unpackFloat(frame.payload + 5);
            g_aim_cmd.timestamp_ms = bsp_time_get_ms();     // 用于判断超时，要是时间差距过大则放弃移动
        }
    }
}

} // namespace

void get_aim_cmd(AimCommand &out) {
    const unsigned long state = bsp_sys_enter_critical();
    out = g_aim_cmd;
    bsp_sys_exit_critical(state);
}

[[noreturn]] void serial_task(void *args) {
    (void)args;

    // trobot.ioc 默认把 USART1 配成了 2Mbps，这里改成 115200 适配 CH340 USB-TTL
    bsp_uart_set_baudrate(HOST_UART, HOST_BAUD);
    bsp_uart_set_callback(HOST_UART, uart_rx_cb);

    for (;;) {
        bool has_req = false;
        float a = 0.0f, b = 0.0f, c = 0.0f;

        // 临界区读取并清除中断写入的请求，防止读到一半被新中断覆盖
        const unsigned long state = bsp_sys_enter_critical();
        if (g_mul_req.pending) {
            a = g_mul_req.a;
            b = g_mul_req.b;
            c = g_mul_req.c;
            g_mul_req.pending = false;
            has_req = true;
        }
        bsp_sys_exit_critical(state);

        // 成功读取到数据开始计算乘积，并且封装
        if (has_req) {
            const float prod = a * b * c;
            uint8_t payload[4];
            proto::packFloat(payload, prod);

            uint8_t tx_buf[proto::MAX_FRAME];
            const size_t tx_len = proto::packFrame(proto::CMD_MUL_RES, payload, 4, tx_buf);
            // 异步发回
            if (tx_len > 0) {
                bsp_uart_send_async(HOST_UART, tx_buf, static_cast<uint32_t>(tx_len));
            }
        }

        os::task::sleep(1);
    }
}
