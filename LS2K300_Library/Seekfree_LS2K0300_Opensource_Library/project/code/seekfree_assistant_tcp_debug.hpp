#pragma once

// 逐飞助手（上位机）TCP 传图调试封装
//
// PC 端：
// - 打开“逐飞助手”
// - 选择：TCP Server
// - 端口：与 init() 里保持一致
// - 选择/绑定：PC 的本机 IP（板子能访问到的那个网卡）
// - 点击连接
//
// 板端：
// - 调用 init(server_ip, port) 建立 TCP 连接并初始化逐飞助手协议回调
// - 每帧调用 send_gray_160x120(gray) 发送图像（灰度 160x120）
//
// 说明：
// - 逐飞助手的图像协议里，灰度图使用 SEEKFREE_ASSISTANT_MT9V03X（大小=width*height）
// - 这里为了稳定，先把 cv::Mat 拷贝到一个固定的连续缓冲区再发送

#include "zf_common_headfile.hpp"

#include <opencv2/core.hpp>

#include <cerrno>
#include <cstring>

namespace seekfree_assistant_tcp_debug
{
#ifndef ASSISTANT_TCP_INIT_DEBUG_PRINT
#define ASSISTANT_TCP_INIT_DEBUG_PRINT 0  // TCP 初始化打印开关：调速度 PID 时默认关闭，避免断连时每秒刷屏
#endif

#ifndef ASSISTANT_RGB565_SWAP_BYTES
#define ASSISTANT_RGB565_SWAP_BYTES 1      // 彩色图传 RGB565 字节序开关：逐飞库对凌瞳类 RGB565 说明是“高位在前”，TCP 发 raw uint16 时需先交换字节
#endif

static constexpr int kGrayImgW = 160;    // 灰度/二值图传宽度：与当前循迹二值图、边线坐标系保持一致
static constexpr int kGrayImgH = 120;    // 灰度/二值图传高度：与当前循迹二值图、边线坐标系保持一致
static constexpr int kColorImgW = 320;   // 彩色图传宽度：直接发送灵眼 Pro 原始彩图
static constexpr int kColorImgH = 240;   // 彩色图传高度：直接发送灵眼 Pro 原始彩图

// 你的工程使用 C++17，这里用 inline 变量避免多 TU 重定义。
inline zf_driver_tcp_client g_tcp;
inline bool g_ready = false;
inline uint8 g_gray_copy[kGrayImgH][kGrayImgW];
inline uint16 g_rgb565_copy[kGrayImgH][kGrayImgW];       // 160x120 彩色调试图紧凑缓冲：协议按 width*height 连续读取，不能复用 320 行步长
inline uint16 g_rgb565_full_copy[kColorImgH][kColorImgW];// 320x240 原彩图发送缓冲：识别 ROI 调试直接使用原始尺寸

enum send_fail_reason_enum
{
    SEND_FAIL_NONE = 0,              // 最近一次发送成功，或当前没有失败信息
    SEND_FAIL_NOT_READY,             // TCP 调试链路尚未 ready
    SEND_FAIL_GRAY_MAT_INVALID,      // 灰度图 Mat 尺寸/类型不符合当前灰度发送接口要求（160x120 CV_8UC1）
    SEND_FAIL_RGB_MAT_INVALID,       // 彩色图 Mat 尺寸/类型不符合当前彩色发送接口要求（160x120 CV_8UC3）
    SEND_FAIL_TCP_SEND_ERROR,        // TCP send() 返回真正错误（如 EPIPE/ECONNRESET）
    SEND_FAIL_TCP_PARTIAL_SEND       // 协议帧未能完整发出，仍有剩余字节
};

inline send_fail_reason_enum g_last_send_fail_reason = SEND_FAIL_NONE; // 最近一次图传失败原因：供外层低频打印排查无图像问题
inline int g_last_send_errno = 0;                                      // 最近一次图传失败对应的 errno：仅在 TCP 发送错误时有意义
inline uint32 g_last_send_remain = 0;                                  // 最近一次图传失败后剩余未发字节数：用于判断是整帧没发完还是首包即失败
inline uint32 g_last_send_phase = 0;                                   // 最近一次图传失败发生在第几个协议发送阶段：1=帧头 2=图像 3=边界点
inline bool g_send_session_failed = false;                             // 当前一次 send_gray/send_rgb565 调用是否发生过 TCP 发送失败
inline uint32 g_send_phase_counter = 0;                                // 当前发送会话里的回调阶段计数：每进一次 tcp_send_wrap 递增 1

inline void set_last_send_fail(send_fail_reason_enum reason, int err, uint32 remain, uint32 phase)
{
    g_last_send_fail_reason = reason; // 记录失败原因枚举，便于外层转成可读字符串
    g_last_send_errno = err;          // 记录最近一次发送错误号，排查 reset/broken pipe 等网络问题
    g_last_send_remain = remain;      // 记录剩余未发送长度，判断失败发生在帧头还是大块图像阶段
    g_last_send_phase = phase;        // 记录失败所在协议阶段
}

inline void reset_send_session_state()
{
    g_send_session_failed = false;               // 开始一次新图传前先清空本次会话失败标志
    g_send_phase_counter = 0;                    // 协议阶段计数器清零：重新从帧头开始统计
    set_last_send_fail(SEND_FAIL_NONE, 0, 0, 0);// 默认认为本次发送成功，只有真正失败时再覆盖
}

inline const char* get_last_send_fail_reason_string()
{
    switch(g_last_send_fail_reason)
    {
        case SEND_FAIL_NONE:             return "none";
        case SEND_FAIL_NOT_READY:        return "tcp_not_ready";
        case SEND_FAIL_GRAY_MAT_INVALID: return "gray_mat_invalid";
        case SEND_FAIL_RGB_MAT_INVALID:  return "rgb_mat_invalid";
        case SEND_FAIL_TCP_SEND_ERROR:   return "tcp_send_error";
        case SEND_FAIL_TCP_PARTIAL_SEND: return "tcp_partial_send";
        default:                         return "unknown";
    }
}

inline const char* get_last_send_fail_phase_string()
{
    switch(g_last_send_phase)
    {
        case 1:  return "header";
        case 2:  return "image";
        case 3:  return "boundary";
        default: return "unknown";
    }
}

inline uint32 tcp_send_wrap(const uint8* buf, uint32 len)
{
    // zf_driver_tcp_client 默认是非阻塞 socket，这里做“尽量发送完”的循环，
    // 避免偶发的 partial send 把逐飞助手协议流打乱。
    g_send_phase_counter++; // 每进入一次回调就表示开始发送本协议的一段数据：依次对应帧头/图像/边界
    uint32 sent = 0;
    while(sent < len)
    {
        uint32 n = g_tcp.send_data(buf + sent, len - sent);
        if(n == 0)
        {
            // 非阻塞暂时发不出去（EAGAIN/EWOULDBLOCK）就稍等再试
            if(errno == EAGAIN || errno == EWOULDBLOCK)
            {
                system_delay_us(1000);
                continue;
            }

            // 其他错误：让上层自行处理（通常需要重连/重启）
            g_send_session_failed = true; // 标记本次图传会话确实失败，外层 send_gray/send_rgb565 需要返回 false
            set_last_send_fail(SEND_FAIL_TCP_SEND_ERROR, errno, len - sent, g_send_phase_counter);
            break;
        }
        sent += n;
    }

    if(sent < len && !g_send_session_failed)
    {
        g_send_session_failed = true; // 理论上这里说明 TCP 回调没有把整段数据发完，协议流已不完整
        set_last_send_fail(SEND_FAIL_TCP_PARTIAL_SEND, errno, len - sent, g_send_phase_counter);
    }

    // 协议栈当前不使用返回值，但仍返回“剩余未发送长度”更符合注释语义。
    return len - sent;
}

inline uint32 tcp_read_wrap(uint8* buf, uint32 len)
{
    uint32 n = g_tcp.read_data(buf, len);
    // zf_driver_tcp_client::read_data() 文档写 “-1 表示错误”，但返回类型是 uint32。
    // 这里把 0xFFFFFFFF 当作错误，直接丢弃。
    if(n == static_cast<uint32>(-1))
    {
        return 0;
    }
    return n;
}

inline bool init(const char* server_ip, uint32 port)
{
    if(g_ready)
    {
        return true;
    }

    if(g_tcp.init(server_ip, port) != 0)
    {
#if ASSISTANT_TCP_INIT_DEBUG_PRINT
        // printf("seekfree_assistant_tcp_debug: tcp init failed (%s:%u)\n", server_ip, (unsigned)port);
#endif
        return false;
    }

    // 将逐飞助手的发送/接收回调挂到 TCP 上
    seekfree_assistant_interface_init(tcp_send_wrap, tcp_read_wrap);

    // 配置图像信息（灰度 160x120）
    seekfree_assistant_camera_information_config(SEEKFREE_ASSISTANT_MT9V03X, g_gray_copy[0], kGrayImgW, kGrayImgH);

    g_ready = true;
    return true;
}

inline bool ready()
{
    return g_ready;
}

inline bool copy_gray_160x120(const cv::Mat& gray)
{
    if(!g_ready)
    {
        set_last_send_fail(SEND_FAIL_NOT_READY, 0, 0, 0);
        return false;
    }
    if(gray.empty() || gray.cols != kGrayImgW || gray.rows != kGrayImgH || gray.type() != CV_8UC1)
    {
        set_last_send_fail(SEND_FAIL_GRAY_MAT_INVALID, 0, 0, 0);
        return false;
    }

    if(gray.isContinuous())
    {
        std::memcpy(g_gray_copy[0], gray.data, kGrayImgW * kGrayImgH);
    }
    else
    {
        for(int y = 0; y < kGrayImgH; y++)
        {
            std::memcpy(g_gray_copy[y], gray.ptr(y), kGrayImgW);
        }
    }
    return true;
}

inline bool send_gray_160x120(const cv::Mat& gray)
{
    reset_send_session_state(); // 每次真正发图前都清空上一帧的发送结果，避免旧失败原因残留
    if(!copy_gray_160x120(gray))
    {
        return false;
    }

    // 显式恢复灰度图发送配置，避免与 RGB565 模式切换后状态残留
    seekfree_assistant_camera_information_config(SEEKFREE_ASSISTANT_GRAY, g_gray_copy[0], kGrayImgW, kGrayImgH);
    seekfree_assistant_camera_boundary_config(NO_BOUNDARY, 0, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr);
    seekfree_assistant_camera_send();
    return !g_send_session_failed; // 只有协议帧完整发完才算本次图传成功
}

inline bool copy_bgr_to_rgb565(const cv::Mat& bgr, int width, int height, uint16* dst_buffer)
{
    if(!g_ready)
    {
        set_last_send_fail(SEND_FAIL_NOT_READY, 0, 0, 0);
        return false;
    }
    if(bgr.empty() || bgr.cols != width || bgr.rows != height || bgr.type() != CV_8UC3)
    {
        set_last_send_fail(SEND_FAIL_RGB_MAT_INVALID, 0, 0, 0);
        return false;
    }
    if(dst_buffer == nullptr)
    {
        set_last_send_fail(SEND_FAIL_RGB_MAT_INVALID, 0, 0, 0);
        return false;
    }

    for(int y = 0; y < height; y++)
    {
        const cv::Vec3b* row = bgr.ptr<cv::Vec3b>(y);
        uint16* dst = dst_buffer + y * width;
        for(int x = 0; x < width; x++)
        {
            // OpenCV 默认 BGR 排列，转换为 RGB565
            const uint8 b = row[x][0];
            const uint8 g = row[x][1];
            const uint8 r = row[x][2];
            uint16 rgb565 = (uint16)(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)); // 标准 RGB565 打包结果：逻辑颜色值本身没有问题
#if ASSISTANT_RGB565_SWAP_BYTES
            rgb565 = (uint16)((rgb565 >> 8) | (rgb565 << 8));                         // 按“高字节在前”交换字节：修正上位机看到花花绿绿的问题
#endif
            dst[x] = rgb565;                                                           // 写入固定发送缓冲区：后续逐飞协议直接按内存顺序发送
        }
    }
    return true;
}

inline bool copy_bgr_to_rgb565_160x120(const cv::Mat& bgr)
{
    return copy_bgr_to_rgb565(bgr, kGrayImgW, kGrayImgH, g_rgb565_copy[0]); // 兼容旧接口：彩色 160x120 调试路径继续可用
}

inline bool copy_bgr_to_rgb565_320x240(const cv::Mat& bgr)
{
    return copy_bgr_to_rgb565(bgr, kColorImgW, kColorImgH, g_rgb565_full_copy[0]); // 彩色原图发送接口：识别框调试使用 320x240 坐标
}

inline bool send_rgb565_160x120(const cv::Mat& bgr)
{
    reset_send_session_state(); // 彩色图发送前同样清空上一帧的发送状态
    if(!copy_bgr_to_rgb565_160x120(bgr))
    {
        return false;
    }

    // 切换为 RGB565 图像发送模式，清除边线叠加配置（由图像自身颜色承载）
    seekfree_assistant_camera_information_config(SEEKFREE_ASSISTANT_RGB565, g_rgb565_copy[0], kGrayImgW, kGrayImgH);
    seekfree_assistant_camera_boundary_config(NO_BOUNDARY, 0, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr);
    seekfree_assistant_camera_send();
    return !g_send_session_failed; // 只有协议帧完整发完才认为彩色图发送成功
}

inline bool send_rgb565_320x240(const cv::Mat& bgr)
{
    reset_send_session_state(); // 彩色原图发送前同样清空上一帧的发送状态
    if(!copy_bgr_to_rgb565_320x240(bgr))
    {
        return false;
    }

    seekfree_assistant_camera_information_config(SEEKFREE_ASSISTANT_RGB565, g_rgb565_full_copy[0], kColorImgW, kColorImgH);
    seekfree_assistant_camera_boundary_config(NO_BOUNDARY, 0, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr);
    seekfree_assistant_camera_send();
    return !g_send_session_failed;
}

// 发送灰度图，并让逐飞助手按 X 边界数组叠加 3 条彩色线（左/中/右）。
// - x1/x2/x3: 长度为 dot_num 的横坐标数组（推荐 dot_num=120, 与图像高度一致）
// - 数组元素按“行号 y -> 对应 x 坐标”的方式组织
inline bool send_gray_160x120_with_x_boundaries(const cv::Mat& gray,
                                                const uint8* x1,
                                                const uint8* x2,
                                                const uint8* x3,
                                                uint16 dot_num = kGrayImgH)
{
    reset_send_session_state(); // 带边界点的灰度图发送也要重置本次发送会话状态
    if(!copy_gray_160x120(gray))
    {
        return false;
    }

    // 显式恢复灰度图发送配置，避免与 RGB565 模式切换后状态残留
    seekfree_assistant_camera_information_config(SEEKFREE_ASSISTANT_GRAY, g_gray_copy[0], kGrayImgW, kGrayImgH);
    // 使用逐飞库自带边线协议，边线颜色由上位机统一渲染，便于在白赛道上高对比观察。
    seekfree_assistant_camera_boundary_config(
        X_BOUNDARY,
        dot_num,
        const_cast<uint8*>(x1),
        const_cast<uint8*>(x2),
        const_cast<uint8*>(x3),
        nullptr,
        nullptr,
        nullptr
    );
    seekfree_assistant_camera_send();
    return !g_send_session_failed;
}

// 在发送图像前，按给定矩形在图像上画一个 1 像素边框（用于调 ROI/裁剪范围）。
// - rect 坐标基于 160x120 图像
// - 仅修改本地拷贝 g_gray_copy，不影响原始 Mat
inline bool send_gray_160x120_with_box(const cv::Mat& gray, int x0, int y0, int w, int h, uint8 color = 255)
{
    reset_send_session_state(); // 画框发送也需要重置发送状态，便于准确打印失败原因
    if(!copy_gray_160x120(gray))
    {
        return false;
    }

    if(w <= 0 || h <= 0)
    {
        // 无效框：仍然发送原图
        seekfree_assistant_camera_send();
        return !g_send_session_failed;
    }

    int x1 = x0 + w - 1;
    int y1 = y0 + h - 1;
    x0 = x0 < 0 ? 0 : (x0 >= kGrayImgW ? kGrayImgW - 1 : x0);
    y0 = y0 < 0 ? 0 : (y0 >= kGrayImgH ? kGrayImgH - 1 : y0);
    x1 = x1 < 0 ? 0 : (x1 >= kGrayImgW ? kGrayImgW - 1 : x1);
    y1 = y1 < 0 ? 0 : (y1 >= kGrayImgH ? kGrayImgH - 1 : y1);

    // top/bottom
    for(int x = x0; x <= x1; x++)
    {
        g_gray_copy[y0][x] = color;
        g_gray_copy[y1][x] = color;
    }
    // left/right
    for(int y = y0; y <= y1; y++)
    {
        g_gray_copy[y][x0] = color;
        g_gray_copy[y][x1] = color;
    }

    seekfree_assistant_camera_send();
    return !g_send_session_failed;
}

}  // namespace seekfree_assistant_tcp_debug
