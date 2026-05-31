#pragma once

// 逐飞助手无线串口封装。
// 串口同时承担示波器上发与逐飞助手参数下发解析；TCP 图传仍由独立开关控制。

#include "zf_common_headfile.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

namespace seekfree_assistant_uart_scope
{
inline int g_uart_fd = -1; // 无线串口文件描述符，-1 表示未打开或初始化失败
inline bool g_ready = false; // 串口示波器可用标志，true 表示串口已按指定波特率配置完成

inline speed_t baud_to_termios(int baud)
{
    switch(baud)
    {
        case 115200: return B115200;
        case 230400: return B230400;
        case 460800: return B460800;
        case 921600: return B921600;
        default: return B115200; // 未识别波特率回退 115200，避免 termios 配置失败
    }
}

inline bool ready()
{
    return g_ready && g_uart_fd >= 0;
}

inline uint32 write_buffer(const uint8* buff, uint32 length)
{
    if(!ready() || buff == nullptr || length == 0)
    {
        return length;
    }

    uint32 sent = 0; // 本次串口写入成功字节数（单位：字节）：用于返回剩余未发送长度，匹配逐飞助手回调语义
    while(sent < length)
    {
        const ssize_t written = write(g_uart_fd, buff + sent, (size_t)(length - sent));
        if(written > 0)
        {
            sent += (uint32)written;
            continue;
        }
        if(written < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
        {
            break; // 非阻塞串口暂时写不进去时直接返回剩余长度，避免卡住 2ms 控制回调
        }
        break;
    }
    return length - sent;
}

inline uint32 read_buffer(uint8* buff, uint32 length)
{
    if(!ready() || buff == nullptr || length == 0)
    {
        return 0;
    }

    const ssize_t received = read(g_uart_fd, buff, (size_t)length);
    if(received > 0)
    {
        return (uint32)received;
    }
    return 0; // 非阻塞串口无数据或被中断时，本轮不解析新参数
}

inline bool init(const char* device_path, int baud)
{
    if(g_ready)
    {
        return true;
    }
    if(device_path == nullptr || device_path[0] == '\0')
    {
        return false;
    }

    g_uart_fd = open(device_path, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if(g_uart_fd < 0)
    {
        return false;
    }

    termios tio;
    std::memset(&tio, 0, sizeof(tio));
    if(tcgetattr(g_uart_fd, &tio) != 0)
    {
        close(g_uart_fd);
        g_uart_fd = -1;
        return false;
    }

    cfmakeraw(&tio);
    const speed_t termios_baud = baud_to_termios(baud);
    cfsetispeed(&tio, termios_baud);
    cfsetospeed(&tio, termios_baud);
    tio.c_cflag |= (CLOCAL | CREAD); // 本地连接并允许接收，适配无线串口透明传输
    tio.c_cflag &= ~CRTSCTS;         // 关闭硬件流控，常见无线串口只接 TX/RX/GND
    tio.c_cflag &= ~CSTOPB;          // 1 个停止位
    tio.c_cflag &= ~PARENB;          // 无校验
    tio.c_cflag &= ~CSIZE;
    tio.c_cflag |= CS8;              // 8 数据位
    tio.c_cc[VMIN] = 0;              // 非阻塞读取，不等待固定字节数
    tio.c_cc[VTIME] = 0;             // 非阻塞读取，不增加额外等待时间

    if(tcsetattr(g_uart_fd, TCSANOW, &tio) != 0)
    {
        close(g_uart_fd);
        g_uart_fd = -1;
        return false;
    }

    tcflush(g_uart_fd, TCIOFLUSH);
    g_ready = true;
    seekfree_assistant_interface_init(write_buffer, read_buffer); // 将逐飞助手调参收发回调切到无线串口，供 seekfree_assistant_data_analysis() 解析参数包
    return true;
}

inline uint8 sum_bytes(const uint8* buffer, uint32 length)
{
    uint8 sum = 0;
    while(length-- > 0)
    {
        sum += *buffer++;
    }
    return sum;
}

inline bool send_oscilloscope(const float* data, int count)
{
    if(!ready() || data == nullptr || count <= 0)
    {
        return false;
    }
    if(count > SEEKFREE_ASSISTANT_SET_OSCILLOSCOPE_COUNT)
    {
        count = SEEKFREE_ASSISTANT_SET_OSCILLOSCOPE_COUNT;
    }

    seekfree_assistant_oscilloscope_struct packet;
    std::memset(&packet, 0, sizeof(packet));
    packet.head = SEEKFREE_ASSISTANT_SEND_HEAD;
    packet.channel_num = (uint8)(SEEKFREE_ASSISTANT_CAMERA_OSCILLOSCOPE | (count & 0x0f));
    packet.length = (uint8)(sizeof(seekfree_assistant_oscilloscope_struct) -
                            (SEEKFREE_ASSISTANT_SET_OSCILLOSCOPE_COUNT - count) * sizeof(float));
    for(int i = 0; i < count; i++)
    {
        packet.data[i] = data[i];
    }
    packet.check_sum = 0;
    packet.check_sum = sum_bytes(reinterpret_cast<const uint8*>(&packet), packet.length);

    const uint8* bytes = reinterpret_cast<const uint8*>(&packet);
    int remain = packet.length; // 本次示波器包长度，单位：字节
    while(remain > 0)
    {
        const ssize_t written = write(g_uart_fd, bytes, (size_t)remain);
        if(written > 0)
        {
            bytes += written;
            remain -= (int)written;
            continue;
        }
        if(written < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
        {
            return false; // 2ms 控制回调里不等待串口缓冲区，发不完就丢本包尾部
        }
        return false;
    }
    return remain == 0;
}
} // namespace seekfree_assistant_uart_scope
