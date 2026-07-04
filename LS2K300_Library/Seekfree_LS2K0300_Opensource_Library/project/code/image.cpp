#include <iostream>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include "zf_common_headfile.hpp"
#include <opencv2/opencv.hpp>
#include "image.h"
#include "pid_select.h"
#include "curve_pid_hysteresis.hpp"
#include "red_trigger_component.hpp"
#include "Rot.h" // 逆透视函数声明：优先复用 Rot.c 中的映射表与矩阵实现
#include "seekfree_assistant_tcp_debug.hpp"
#include "seekfree_assistant_uart_scope.hpp"
#include "lq_camera_ex.hpp"
void clean_frame(); // 安全停机输出清零函数前置声明：供 PIT 回调和退出收尾共用
static std::unique_ptr<lq_camera_ex> g_lq_camera; // 灵眼 Pro 摄像头对象：延迟到 initCamera() 创建，避免全局构造阶段提前占用设备
cv::Mat frame, frame2, gray_frame_full, gray_frame, compressed, debug_tx_frame, debug_tx_color_frame;  // 图像缓存：原图、缩放图、原图灰度、缩放灰度、二值图、灰度调试图、彩色调试图
zf_device_imu imu_dev;                           // 逐飞 IMU 设备对象：复用官方库完成 IMU660/963 自动识别、初始化与原始角速度读取
zf_device_dl1x podao_tof_dev;                    // 坡道检测 DL1X 测距设备对象：只用于坡道状态机读取距离，不参与普通循迹主流程
enum dl1x_device_type_enum podao_tof_type = NO_FIND_DEVICE; // 坡道 TOF 设备类型：NO_FIND_DEVICE 表示未接入或初始化失败，坡道状态机自动旁路
volatile uint8_t frame_ready = 0;               // 图像帧就绪标志：ImageProcess 完成边线与调试图构建后置 1
volatile uint8_t g_imu_ready = 0;               // IMU 就绪标志：1 表示初始化成功且允许把陀螺仪数据接入 2ms 角速度环
volatile float g_gyro_z_snapshot = 0.0f;        // 当前 2ms 内环采样到的 Z 轴角速度原始值：仅由内环控制回调写入，供角速度环直接读取
volatile float g_yaw_rate_target_snapshot = 0.0f; // 当前 8ms 方向外环产出的目标角速度：单位为 IMU Z 轴原始角速度口径，仅供 2ms 角速度环读取
volatile float g_yaw_rate_target_raw_snapshot = 0.0f; // 当前 8ms 方向外环限幅后的原始目标角速度：供示波器对比目标链路
extern volatile float g_error_snapshot;         // 纯跟踪误差快照前置声明：串口示波器打开后电机回调里的波形发送会先用到它
volatile uint8_t g_flag_weapon = 0;             // 三大类标志位-武器类（one-hot）
volatile uint8_t g_flag_supply = 0;             // 三大类标志位-补给类（one-hot）
volatile uint8_t g_flag_vehicle = 0;            // 三大类标志位-交通工具类（one-hot）
volatile int g_last_big_class = -1;             // 最近一次有效大类：0/1/2，-1 表示无效
volatile uint8_t g_infer_done = 0;              // 推理完成标志：仅在高置信度有效结果时置 1，下一红块触发时清 0
volatile float g_infer_confidence = 0.0f;       // 最近一次推理置信度（0~1）
volatile uint8_t g_infer_lock = 0;              // 推理锁：一次有效推理后置 1，直到“红块消失+下一个红块触发”才解锁
volatile float g_main_image_fps = 0.0f;         // 主图像处理帧率（单位：fps）：统计主循环每秒完成多少次整帧图像处理，供逐飞助手波形显示
volatile uint8_t g_red_roi_preview_active = 0;  // 红块 ROI 框选有效标志：1 表示当前图传应在整帧图像上框出分类裁剪区域
volatile uint8_t g_red_infer_ready_cache = 0;   // 推理触发缓存标志：1 表示本帧已准备好 48x48 ROI，等待 main.cpp 取走并推理
volatile uint8_t g_class_prepare_active = 0;    // 分类准备态标志：红块已稳定触发但 NCNN 结果未生效时置 1，用于提前缩短预瞄减少绕行滞后
volatile uint8_t g_red_trigger_pid_brake_active = 0; // 红块触发 PID 刹停锁定标志：1=速度目标持续压为 0，程序继续采集/图传/推理，仅用于调试触发距离
volatile uint8_t g_red_slowdown_active = 0;     // 红块提前减速状态：1=红色白黑跳变有效列数达到减速阈值，速度决策在普通状态下叠加减速系数
volatile int g_red_slowdown_hold_distance = 0;  // 红块提前减速累计里程（单位：左右编码器绝对步数和）：触发减速后累计，模型任务/路障/超时任一成立后清零
// ===================== 本轮新增调参总区 =====================
// 调参顺序：先看圆环2最小误差，再调红块提前减速阈值，最后调红块减速系数。
// 圆环2后半段仍转不够时适当增大 kRoundState2ReadyMinError*；出现过度内切或反打时先减小该值。
// 红块误减速时增大 RED_EDGE_SLOWDOWN_MIN_POINTS / RED_EDGE_TRIGGER_MIN_POINTS；来不及减速时先降低有效列数阈值，再减小 g_red_slowdown_speed_scale。
static constexpr float kRoundState2ReadyMinErrorLeftPx = 15.0f; // 左圆环状态2后半段最小误差（单位：像素）：误差过小或反向时至少保持该正向误差
static constexpr float kRoundState2ReadyMinErrorRightPx = -15.0f; // 右圆环状态2后半段最小误差（单位：像素）：误差过小或反向时至少保持该负向误差
float g_red_slowdown_speed_scale = 0.3f;       // 红块提前减速系数（范围建议 0~1）：只乘在正常速度结果上，值越小减速越明显
int g_red_slowdown_hold_distance_max = 8200;  // 红块提前减速最大保持里程（单位：左右编码器绝对步数和）：模型迟迟未置任务时超过该值强制结束减速
cv::Mat g_red_roi64_cache;                      // 48x48 彩色 ROI 缓存：沿用原变量名，减少对现有结构的连锁改动
int g_red_roi_box_x = 0;                        // 红块 ROI 框选左上角 x（基于 320x240 原图坐标系）：仅用于彩图传调试显示
int g_red_roi_box_y = 0;                        // 红块 ROI 框选左上角 y（基于 320x240 原图坐标系）：仅用于彩图传调试显示
int g_red_roi_box_w = 0;                        // 红块 ROI 框选宽度（像素，基于 320x240 原图坐标系）：仅用于彩图传调试显示
int g_red_roi_box_h = 0;                        // 红块 ROI 框选高度（像素，基于 320x240 原图坐标系）：仅用于彩图传调试显示
int g_red_roi_quad_x[4] = {0, 0, 0, 0};          // 红块 ROI 四边形 x 坐标（基于 320x240 原图坐标系）：用于按真实裁剪范围画框
int g_red_roi_quad_y[4] = {0, 0, 0, 0};          // 红块 ROI 四边形 y 坐标（基于 320x240 原图坐标系）：用于按真实裁剪范围画框
int g_red_upper_edge_active = 0;                 // 红块上沿线显示开关：用于在彩图传中直接标出法线框的依据边
int g_red_upper_edge_x[2] = {0, 0};              // 红块上沿线左右端点 x（基于 320x240 原图坐标系）
int g_red_upper_edge_y[2] = {0, 0};              // 红块上沿线左右端点 y（基于 320x240 原图坐标系）
int g_red_lower_edge_active = 0;                 // 原始红块下沿线显示开关：用于在彩图传中对比白黑跳变边
int g_red_lower_edge_x[2] = {0, 0};              // 原始红块下沿线左右端点 x（基于 320x240 原图坐标系）
int g_red_lower_edge_y[2] = {0, 0};              // 原始红块下沿线左右端点 y（基于 320x240 原图坐标系）
volatile sig_atomic_t g_runtime_shutdown_requested = 0; // 运行时退出请求标志：SIGTERM/SIGINT 只负责置位，避免在信号处理里直接做硬件释放
static uint8_t g_runtime_shutdown_done = 0;            // 统一安全停机是否已执行完成：防止 stop/restart 边界下重复 stop PIT 或重复释放摄像头
int g_red_slowdown_enable = 1; // 红块提前减速总开关：1=允许红色白黑跳变达到阈值后压低普通巡线速度，0=只触发分类不提前减速

// 分类任务模式：由推理结果映射而来，优先级高于普通循迹
enum
{
    TASK_MODE_NONE = 0,
    TASK_MODE_LEFT = 1,
    TASK_MODE_RIGHT = 2,
    TASK_MODE_STRAIGHT = 3,
};
volatile uint8_t g_task_mode = TASK_MODE_NONE;  // 当前分类任务模式
volatile int g_task_progress = 0;               // 当前任务已执行里程（编码器累计）
int g_preview_bias_x = 0;                       // 预瞄点横向偏移量（单位：像素，仅作用于控制/显示的预瞄点，不改动整条中线数组）

enum
{
    PREVIEW_SOURCE_MID = 0,
    PREVIEW_SOURCE_LEFT_EDGE = 1,
    PREVIEW_SOURCE_RIGHT_EDGE = 2,
};
int g_preview_source_mode = PREVIEW_SOURCE_MID; // 当前预瞄点来源模式：0=正常中线，1=左边线，2=右边线；仅在路障/分类绕行阶段切换

#ifndef INFER_CONF_THRESHOLD
#define INFER_CONF_THRESHOLD 0.80f               // 置信度阈值：>=80% 才允许触发分类标志位
#endif

#ifndef CLASS_TASK_HOLD_TICKS
#define CLASS_TASK_HOLD_TICKS 2000              // 分类任务最短持续里程（编码器累计值）
#endif
int g_class_prepare_yumao = 16;                         // 分类准备态预瞄点索引（单位：重采样点）：红块已确认但结果未返回时提前收近预瞄，减少“冲过去才绕”的滞后
int g_class_fixed_turn_out_distance = 2000;              // 分类左/右绕行保持里程前半段（单位：左右编码器绝对步数和）：沿边线绕行时参与总保持距离计算
int g_class_fixed_turn_back_distance = 2000;             // 分类左/右绕行保持里程后半段（单位：左右编码器绝对步数和）：沿边线绕行时参与总保持距离计算
float g_class_edge_lost_fallback_error_px = 25.0f;       // 分类沿边线绕行丢边线兜底误差（单位：像素）：只在对应边线预瞄点取不到时按绕行方向给固定误差，防止误差回零
float g_luzhang_edge_lost_fallback_error_px = 25.0f;     // 路障沿边线绕行丢边线兜底误差（单位：像素）：只在对应边线预瞄点取不到时按路障方向给固定误差，防止绕行突然回正

#ifndef SOFT_START_RELEASE_SPEED
#define SOFT_START_RELEASE_SPEED 90              // 缓启动释放速度阈值（单位：编码器计数/控制周期）：只在停车后刚起步这小段速度内做缓升，超过后立刻回到原正常速度链
#endif

#ifndef SOFT_START_STEP_PER_2MS
#define SOFT_START_STEP_PER_2MS 1                // 缓启动每个 2ms 内环最多增加的速度指令（单位：编码器计数/控制周期）：值越小起步越柔和，值越大起步越直接
#endif

#ifndef SOFT_START_STEP_INTERVAL_2MS
#define SOFT_START_STEP_INTERVAL_2MS     8       // 缓启动加拍节拍（单位：2ms 中断次数）：取 2 表示每累计 2 次 2ms 中断才给一次 +1，值越大起步越慢越柔
#endif

static inline void reset_classification_runtime_state()
{
    g_flag_weapon = 0;             // 武器类标志位清零：关闭推理时不允许旧分类结果残留到控制链
    g_flag_supply = 0;             // 补给类标志位清零：关闭推理时不允许旧分类结果残留到控制链
    g_flag_vehicle = 0;            // 交通工具类标志位清零：关闭推理时不允许旧分类结果残留到控制链
    g_last_big_class = -1;         // 最近一次大类复位：终端和状态机都回到“无分类”状态
    g_infer_done = 0;              // 推理完成标志清零：避免 xunxian_celue() 继续消费旧事件
    g_infer_confidence = 0.0f;     // 推理置信度清零：关闭推理时不再保留历史数值
    g_infer_lock = 0;              // 推理锁清零：后续重新打开分类功能时可直接重新触发
    g_task_mode = TASK_MODE_NONE;  // 分类任务模式复位：关闭推理时只保留普通循迹/元素策略
    g_task_progress = 0;           // 分类任务里程清零：防止后续重新打开时沿用旧累计值
    g_red_slowdown_active = 0;     // 红块提前减速状态清零：关闭分类链时不再让旧红块检测结果影响速度
    g_red_slowdown_hold_distance = 0; // 红块提前减速累计里程清零：复位分类链时不继承上一轮红块减速超时状态
    g_red_roi_preview_active = 0;  // ROI 框显示关闭：图传不再叠加分类裁剪框
    g_red_infer_ready_cache = 0;   // ROI 就绪事件清零：main.cpp 不会再读到待推理缓存
    g_class_prepare_active = 0;    // 分类准备态清零：关闭或复位分类链时不允许旧红块触发继续影响预瞄点
    g_red_roi64_cache.release();   // 48x48 ROI 缓存释放：减少关闭推理时的无效内存占用
    g_red_roi_box_x = 0;           // ROI 框左上角 x 清零：防止图传残留旧红框
    g_red_roi_box_y = 0;           // ROI 框左上角 y 清零：防止图传残留旧红框
    g_red_roi_box_w = 0;           // ROI 框宽度清零：关闭推理后不再画框
    g_red_roi_box_h = 0;           // ROI 框高度清零：关闭推理后不再画框
    g_red_upper_edge_active = 0;   // 红块上沿线关闭：防止图传残留旧上沿
    g_red_upper_edge_x[0] = g_red_upper_edge_x[1] = 0;
    g_red_upper_edge_y[0] = g_red_upper_edge_y[1] = 0;
    g_red_lower_edge_active = 0;   // 原始红块下沿线关闭：防止图传残留旧下沿
    g_red_lower_edge_x[0] = g_red_lower_edge_x[1] = 0;
    g_red_lower_edge_y[0] = g_red_lower_edge_y[1] = 0;
    for(int i = 0; i < 4; i++)
    {
        g_red_roi_quad_x[i] = 0;   // ROI 四边形 x 清零：防止图传残留旧红框
        g_red_roi_quad_y[i] = 0;   // ROI 四边形 y 清零：防止图传残留旧红框
    }
}
void update_big_class_flags(int big_class, float confidence)
{
#if !CLASSIFY_INFER_ENABLE
    reset_classification_runtime_state(); // 分类总开关关闭时直接清空所有推理状态，避免其他入口误置标志位
    return;
#endif
    // 先清空旧状态，保证每次调用都从“无分类”开始
    g_flag_weapon = 0;
    g_flag_supply = 0;
    g_flag_vehicle = 0;
    g_last_big_class = -1;
    g_infer_done = 0;
    g_infer_confidence = confidence;

    // 低于阈值不触发后续逻辑（不置分类标志、不置推理完成事件）
    if(confidence < INFER_CONF_THRESHOLD)
    {
        return;
    }

    // 仅在高置信度下置 one-hot 标志位，并通知策略层“本次推理可用”
    if(big_class == 0)
    {
        g_flag_weapon = 1;
        g_last_big_class = 0;
        g_infer_done = 1;
        g_infer_lock = 1;
        g_class_prepare_active = 0; // 高置信结果已返回，准备态结束，后续直接由分类任务模式控制预瞄与绕行方向
        g_task_mode = TASK_MODE_LEFT; // 武器类立即进入左绕：避免等 xunxian_celue() 下一轮再消费事件导致控制点滞后一帧
        g_task_progress = 0;
        g_red_slowdown_active = 0; // 模型已置左绕标志，提前减速任务完成，后续速度交给分类绕行固定速度
        g_red_slowdown_hold_distance = 0; // 清空本轮红块减速保持里程：防止分类绕行结束后继续沿用旧减速状态
    }
    else if(big_class == 1)
    {
        g_flag_supply = 1;
        g_last_big_class = 1;
        g_infer_done = 1;
        g_infer_lock = 1;
        g_class_prepare_active = 0; // 高置信结果已返回，准备态结束，后续直接由分类任务模式控制预瞄与绕行方向
        g_task_mode = TASK_MODE_RIGHT; // 补给类立即进入右绕：减少“指令已下达但控制点还没反应”的等待
        g_task_progress = 0;
        g_red_slowdown_active = 0; // 模型已置右绕标志，提前减速任务完成，后续速度交给分类绕行固定速度
        g_red_slowdown_hold_distance = 0; // 清空本轮红块减速保持里程：防止分类绕行结束后继续沿用旧减速状态
    }
    else if(big_class == 2)
    {
        g_flag_vehicle = 1;
        g_last_big_class = 2;
        g_infer_done = 1;
        g_infer_lock = 1;
        g_class_prepare_active = 0; // 高置信结果已返回，车辆类不做绕行/直行任务，只锁住本轮红块避免重复推理
        g_task_mode = TASK_MODE_NONE; // 车辆类按普通当前元素继续跑：不切速度、不改预瞄、不冻结圆环/十字
        g_task_progress = 0;
        g_red_slowdown_active = 0; // 车辆类确认后结束提前减速，后续速度回到当前普通/元素速度链
        g_red_slowdown_hold_distance = 0; // 清空本轮红块减速保持里程：防止任务结束后继续压普通巡线速度
    }
}

void update_big_class_flags(int big_class)
{
    update_big_class_flags(big_class, 1.0f);
}
//uint8_t rgay_image[LCDH][LCDW];    // 图像数组
//uint8_t* mt9v03x_image;
int sock;  // 添加socket全局变量定义
const uint8 LCDH = 120;
const uint8 LCDW = 160;
static constexpr int CAMERA_FRAME_W = 320; // 灵眼 Pro 原始彩图宽度：识别 ROI 与彩图传使用原图坐标
static constexpr int CAMERA_FRAME_H = 240; // 灵眼 Pro 原始彩图高度：识别 ROI 与彩图传使用原图坐标
static constexpr int CAMERA_TO_TRACK_SCALE = 2; // 原图到循迹图固定 2:1 缩放，保持 160x120 控制链不变
uint8 Pixle[LCDH][LCDW];
//SystemDatatype SystemData = { {0.0, 0} };
int OUT_OF_TRACK_THRESHOLD = 4;//"偏离赛道的阈值"
int out_of_track_counter = 0;//用于累计检测不到赛道的帧数
bool current_out_of_track = false;//当前是否检测到赛道标志位
bool out_of_track = false;//最终判定偏离赛道的标志位
int chujie = 0;
uint8 yuanhuan_pid = 0;
uint8 xunji_pid = 1;

uint8 white_jiansu_yuzhi = 15;
int jiansu_sudu  = 65;
int jiansu_licheng = 4000;
int jiansu_lengque = 8000;


float P_fx = 19;// 方向外环 P：当前运行时实际使用值，默认跟随“普通巡线”参数档
float P_fx2 = 0;// 方向环二次项系数：用于 e*abs(e)*Kp2，大误差时额外增强转向力度
float D_fx = 1.4;// 方向外环 D：当前运行时实际使用值，默认跟随“普通巡线”参数档
float GKD =0.1;// 旧方向环角速度阻尼系数：三级串级启用后不再直接参与控制，保留仅用于历史参数记录与回退参考
float P_gyro = 0.1f; // 角速度环 P 系数：目标角速度误差到 steer 输出的主增益，默认先按旧 GKD 等效手感起步
float I_gyro = 0.0f; // 角速度环 I 系数：用于修正持续存在的角速度静差，默认先关闭，避免初次联调时积分抢控制权
float D_gyro = 0.0f; // 角速度环 D 系数：用于抑制角速度环快速抖动，默认先关闭，后续再按实车振荡情况少量加入
float gyro_target_scale = 1.0f; // 外环 steer 到目标角速度的缩放系数：默认与 P_gyro=0.1 配套，尽量保持旧“方向环+GKD”初始手感
float g_yaw_rate_target_limit_abs = 8000.0f; // 目标角速度绝对值限幅（单位：IMU Z 原始计数）：同时限制图像外环和手动 ch7 给到 2ms 角速度环的目标，<=0 表示关闭限幅
float g_direction_outer_d_err_limit_px = 1.5f; // 方向外环 D 项单拍误差变化限幅（像素）：限制坏帧/预瞄点小跳动被 D_fx 放大

float P_fx_curve; // 弯道方向外环 P（单位：转向量/像素误差）：普通巡线曲率 blend=1 时替代 P_fx，默认略强于普通巡线 P=31.2
float D_fx_curve; // 弯道方向外环 D（单位：转向量/像素差分）：普通巡线曲率 blend=1 时替代 D_fx，默认保持当前普通巡线 D，避免车感突变
float Speed_Diffen_xishu_curve; // 弯道差速系数（单位：无量纲）：判断为弯道时替代 Speed_Diffen_xishu，越大左右轮速度差越明显
float k_jia_curve; // 弯道加速侧差速系数（单位：无量纲）：判断为弯道时替代 k_jia，只在普通巡线弯道滞回切换时生效
float k_jian_curve; // 弯道减速侧差速系数（单位：无量纲）：判断为弯道时替代 k_jian，只在普通巡线弯道滞回切换时生效
float P_gyro_curve; // 弯道角速度环 P（单位：转向量/IMU Z 原始计数）：满弯滞回打开后替代 P_gyro
float I_gyro_curve; // 弯道角速度环 I（单位：转向量/(IMU Z 原始计数累计)）：满弯滞回打开后替代 I_gyro
float D_gyro_curve; // 弯道角速度环 D（单位：转向量/IMU Z 原始计数差分）：满弯滞回打开后替代 D_gyro
float gyro_target_scale_curve; // 弯道目标角速度缩放（单位：IMU Z 原始计数/转向量）：满弯滞回打开后替代 gyro_target_scale
float aver_Speed_curve; // 弯道 PID 基础速度（单位：编码器计数/控制周期）：普通巡线进入弯道 PID 档后替代 aver_Speed
int yumao_curve; // 弯道 PID 预瞄点索引（单位：重采样中线点序号）：普通巡线进入弯道 PID 档后替代 yumao
uint8_t g_segmented_direction_pid_enable = 1; // 分段方向 PID 开关：1=普通巡线 P/D 平滑过渡且差速参数满弯滞回切换，0=完全沿用普通 P/D 和差速
float g_curve_pid_straight_score_px = 20.0f; // 分段 PID 直道阈值（单位：像素）：近远预瞄横向差+误差兜底低于该值时 blend=0
float g_curve_pid_full_curve_score_px = 22.0f; // 分段 PID 满弯阈值（单位：像素）：综合曲率分达到该值时 blend=1
float g_curve_pid_error_weight = 0.9f; // 分段 PID 误差兜底权重（单位：无量纲）：远点不足时用当前误差参与弯道判断
float g_curve_pid_blend_alpha = 0.7f; // 分段 PID 低通新值权重（单位：0~1）：只用于 P/D 平滑过渡，越小越稳，越大越跟手
float g_curve_pid_diff_hysteresis_px = 8.0f; // 分段 PID 差速滞回宽度（单位：像素）：满弯阈值打开，低于 full-hysteresis 后才释放弯道差速档
volatile float g_curve_pid_blend_snapshot = 0.0f; // 分段 PID P/D 混合快照（单位：0~1）：0=普通 P/D，1=弯道 P/D
volatile uint8_t g_curve_diff_active_snapshot = 0; // 弯道差速滞回快照：1=当前普通巡线保持弯道差速档
uint8_t g_curve_pid_debug_print_enable = 0; // 分段 PID 判断打印开关：1=低频打印直弯判断值，0=关闭；只影响终端输出
int g_curve_pid_debug_print_interval = 60; // 分段 PID 判断打印间隔（单位：图像帧）：越小越方便观察，越大越不影响实时性

uint8_t g_assistant_disconnect_direction_outer = 0; // 角速度环单独联调开关：默认 0 走正常跑车主流程；置 1 时才断开 8ms 方向外环，改为上位机手动下发目标角速度
float g_assistant_yaw_rate_target = 0.0f; // 上位机手动角速度目标：单独联调角速度环时直接替代方向外环输出，允许正负双向调节
uint8_t g_assistant_speed_loop_tune_enable = 0; // 速度环单独联调开关：默认 0 走整车速度决策；置 1 时忽略图像速度链和方向差速，只用 ch8 目标速度调左右速度环
float g_assistant_speed_loop_target = 0.0f; // 上位机手动目标速度，单位：编码器计数/2ms 控制周期口径；仅在速度环单独联调开关置 1 时生效

uint8_t g_error_sq_speed_enable = 1; // 误差平方动态速度总开关：0 表示关闭并保持现有车感，1 表示按误差阈值后平方结果动态降低基础速度
float g_error_sq_speed_deadband_px = 5.0f; // 误差平方兜底项死区阈值（单位：像素，基于当前 160x120 预瞄点横向误差）：小于等于该值时不追加误差兜底降速
float g_error_sq_speed_gain = 0.04;//0.03f; // 误差平方兜底项增益（单位：速度指令/像素^2）：只作用于超过死区后的横向误差平方项
float g_error_sq_speed_min_ratio = 0.78; // 动态速度统一最低速度比例（单位：无量纲，相对当前基础速度 aver_Speed）：曲率前馈与误差兜底叠加后也不会低于该比例
int g_curve_ff_speed_far_offset = 8; // 曲率前馈远点偏移层数（单位：重采样后点索引，相对当前 yumao）：用于从当前控制线再向前取一个更远点观察前方弯曲趋势
float g_curve_ff_speed_deadband_px = 0.0f; // 曲率前馈死区阈值（单位：像素，基于当前控制线近远两点横向差）：小于等于该值时不做前馈降速
float g_curve_ff_speed_gain = 0.06f; // 曲率前馈平方降速增益（单位：速度指令/像素^2）：只作用于超过死区后的近远点横向差平方项
uint8_t g_dynamic_speed_smooth_enable =1; // 动态速度平滑开关：1=在动态控速开启后叠加曲率低通、速度斜坡和姿态不稳禁提速，0=回到逐帧直接速度
float g_dynamic_speed_curve_filter_alpha = 0.20f; // 曲率低通新值权重（单位：无量纲，0~1）：越小越抗姿态抖动但响应更慢，越大越跟手但更容易速度抖
float g_dynamic_speed_ramp_down_step = 3.5f; // 4动态速度下降斜坡步长（单位：速度指令/图像帧）：越大入弯压速越快，过大仍可能有下压突变
float g_dynamic_speed_ramp_up_step = 0.1f; // 动态速度上升斜坡步长（单位：速度指令/图像帧）：越小出弯提速越慢，连续急弯第二弯越稳但直道恢复更慢
float g_dynamic_speed_unstable_gyro_abs = 2000.0f; // 姿态不稳角速度阈值（单位：IMU Z 原始计数绝对值）：超过后短时间只允许降速不允许提速，过低会长期压速
float g_dynamic_speed_unstable_error_delta_px = 6.0f; // 姿态不稳误差跳变阈值（单位：像素/图像帧）：误差单帧变化过大时禁止提速，抑制画面晃动导致的速度抽动
int g_dynamic_speed_unstable_hold_frames = 5; // 姿态不稳禁提速保持帧数（单位：图像帧）：越大越稳但出弯提速越慢，连续急弯建议从 5 帧起步
uint8_t g_short_preview_speed_slowdown_enable = 1; // 短线预瞄降速开关：1=当前控制线不够 yumao 预瞄层时在动态控速结果上乘降速系数，0=不额外压速
float g_short_preview_speed_slowdown_ratio = 0.78f; // 短线预瞄降速系数（单位：无量纲，0~1）：越小短线弯越保守，过小会明显拖慢出弯和短直道恢复

uint8_t g_preview_missing_switch_longer_side_enable = 1; // 预瞄不足/明显长边切换开关：1=当前侧够不到预瞄层时选更长侧，或两侧都够时另一侧明显更长才切；0=始终优先保持旧侧
int g_preview_longer_side_switch_margin_points = 5; // 两侧都能取到预瞄点时的切换裕量（单位：重采样中线点）：另一侧至少多出该点数才切边，建议 5~8

float g_shizi_fixed_speed = 91.0f; // 十字状态固定速度（单位：编码器计数/控制周期）：进入十字后直接使用该速度，不再走普通动态降速
float g_luzhang_fixed_speed = 65.0f; // 路障绕行固定速度（单位：编码器计数/控制周期）：路障延边线控制时不走普通 85 基础速度，避免绕行阶段突然过快
int g_luzhang_detect_block_after_raoxing_distance = 8000; // 绕行结束后禁止再次判路障的冷却里程（单位：左右编码器绝对步数和）：防止刚绕完又被同一红色块/边线误触发
int g_shizi_exit_distance_max = 15000; // 十字最大保持里程（单位：左右编码器绝对步数和）：第二次检测未及时出现时，超过该里程自动退出十字

// 坡道 TOF 状态机参数区：
// 只在普通巡线进入坡道前触发；TOF 阈值和里程均强依赖实车安装角度，调坡道时优先只改这一组变量。
uint8_t g_podao_enable = 1; // 坡道检测总开关：1=允许 DL1X 触发坡道状态，0=完全旁路并保持原逆透视流程
int g_podao_tof_enter_min = 20; // 坡道触发 TOF 原始距离下限（单位：DL1X in_distance_raw 原始值）：低于该值按无效读数处理
int g_podao_tof_enter_max = 700; // 坡道触发 TOF 原始距离上限（单位：DL1X in_distance_raw 原始值）：距离落在[min,max]并连续满足才认为检测到坡道
int g_podao_tof_confirm_frames = 3; // 坡道 TOF 连续确认帧数（单位：图像帧）：越大越抗误触发，但进入坡道会更晚
int g_podao_detect_distance = 2500; // 检测到坡道后的过渡里程（单位：左右编码器绝对步数和）：达到后切入“在坡道上”状态
int g_podao_on_distance = 6000; // 坡道上保持里程（单位：左右编码器绝对步数和）：达到后进入结束坡道恢复段
int g_podao_end_distance = 500; // 结束坡道恢复段里程（单位：左右编码器绝对步数和）：达到后恢复正常逆透视
int g_podao_min_edge_points = 6; // 坡道左右边线平均生成中线所需最少点数（单位：重采样点）：不足时回退到原中线生成函数
int g_podao_preview_yumao = 20; // 坡道状态专用预瞄点索引（单位：重采样中线点序号）：只在坡道非逆透视状态下替代普通 yumao
float g_podao_fixed_speed = 70.0f; // 坡道状态固定速度（单位：编码器计数/控制周期）：坡道检测到、坡道上、结束坡道三段都使用该速度，不走普通动态控速
float g_podao_error_limit_px = 10.0f; // 坡道误差限幅（单位：像素）：坡道状态下把方向外环输入误差限制在 ±该值，<=0 表示关闭坡道误差限幅
uint8_t g_podao_debug_print_enable = 0; // 坡道调试打印开关：1=低频打印坡道状态，0=关闭；只影响终端输出，不改变控制逻辑
int g_podao_debug_print_interval = 120; // 坡道调试打印间隔（单位：图像帧）：越小越方便观察，越大越不影响实时性

float k_jia=0.01f; // 差速分配系数 k_jia：当前运行时实际使用值，默认跟随“普通巡线”参数档
float k_jian=1.5f; // 差速分配系数 k_jian：当前运行时实际使用值，默认跟随“普通巡线”参数档

float P_fx1 = 5.0;//0.88;//1.31;//0.2;//2;//1.9//2//2
float I_fx1 = 4.0;//0.27;//0.34;//0.03;//0.2f;// 速度环I系数：用于消除稳态误差，当前 5ms 控制周期下建议从很小值开始试
float D_fx1 = 0;//1.2;//0.7;//1.75//1.8//4.6

float P_fx3 = 5.0;//右电机12
float I_fx3 = 4.0;//0.34;//0.03;//0.2f;// 速度环I系数：用于消除稳态误差，当前 5ms 控制周期下建议从很小值开始试
float D_fx3 = 0;

int yumao = 31; // 预瞄点行号：当前运行时实际使用值，默认跟随“普通巡线”参数档
int yumaobeifen = 31;

enum
{
    TRACK_PID_PROFILE_NORMAL = 0,     // 普通巡线参数档：赛道常规循迹默认使用
    TRACK_PID_PROFILE_ROUNDABOUT = 1, // 圆环参数档：圆环状态机切入后使用
};

// 普通巡线/圆环控制参数统一收口：
// 后续优先只改这里，不要再翻到 ImageProcess() 中后段找分支赋值。
// 这里同时收口方向外环、角速度环、预瞄点、差速分配和巡航速度，方便按元素分档整体联调。
struct TrackPidProfile
{
    float P_fx;               // 方向外环 P：图像横向误差到目标 steer 的主增益，单位：转向量/像素误差
    float P_fx2;              // 方向外环二次项：大误差时附加非线性增强项，单位：转向量/像素^2
    float D_fx;               // 方向外环 D：相邻外环误差差分抑振项，单位：转向量/像素差分
    float GKD_legacy;         // 旧方向环角速度阻尼：当前三级串级下仅保留作历史记录与回退参考，不参与实际控制
    float P_gyro;             // 角速度环 P：目标角速度误差到 steer 输出的主增益，单位：转向量/IMU Z 原始计数
    float I_gyro;             // 角速度环 I：目标角速度误差积分增益，单位：转向量/(IMU Z 原始计数累计)
    float D_gyro;             // 角速度环 D：目标角速度误差差分抑振增益，单位：转向量/IMU Z 原始计数差分
    float gyro_target_scale;  // 外环 steer 到目标角速度的缩放系数，单位：IMU Z 原始计数/转向量
    int yumao;                // 预瞄点行号：决定误差计算取图像中哪一行，单位：重采样后中线点序号/行索引
    float Speed_Diffen_xishu; // 普通差速系数：转向量到左右轮差速的比例，单位：无量纲
    float k_jia;              // 差速分配系数 k_jia：沿用你现有左右轮差速分配写法，单位：无量纲
    float k_jian;             // 差速分配系数 k_jian：沿用你现有左右轮差速分配写法，单位：无量纲
    float aver_Speed;         // 巡航基准速度：送入速度环前的基础目标速度，单位：2ms 编码器计数/控制周期
};

struct CurvePidProfile
{
    float P_fx_curve;          // 弯道方向外环 P：P/D 平滑过渡到弯道档时的目标值，单位：转向量/像素误差
    float D_fx_curve;          // 弯道方向外环 D：P/D 平滑过渡到弯道档时的目标值，单位：转向量/像素差分
    float P_gyro_curve;        // 弯道角速度环 P：满弯滞回打开后硬切使用，单位：转向量/IMU Z 原始计数
    float I_gyro_curve;        // 弯道角速度环 I：满弯滞回打开后硬切使用，单位：转向量/(IMU Z 原始计数累计)
    float D_gyro_curve;        // 弯道角速度环 D：满弯滞回打开后硬切使用，单位：转向量/IMU Z 原始计数差分
    float gyro_target_scale_curve; // 弯道目标角速度缩放：满弯滞回打开后硬切使用，单位：IMU Z 原始计数/转向量
    float Speed_Diffen_xishu_curve; // 弯道差速系数：满弯滞回打开后使用，单位：无量纲
    float k_jia_curve;         // 弯道加速侧差速系数：满弯滞回打开后使用，单位：无量纲
    float k_jian_curve;        // 弯道减速侧差速系数：满弯滞回打开后使用，单位：无量纲
    float aver_Speed_curve;    // 弯道 PID 基础速度：普通巡线满弯滞回打开后使用，单位：2ms 编码器计数/控制周期
    int yumao_curve;           // 弯道 PID 预瞄点索引：普通巡线满弯滞回打开后使用，单位：重采样中线点序号
};

// 之前实车联调留下的参数备注保留在这里，后续继续调普通巡线时可直接对照：
// P_fx 参考：19//18;//16.5;//16.2;//17，16;20；150速度//20.34，12.2v,135速度；//19.8，11.6v，120速度//18，11.8v,100速度；//12.5，11.5v，85速度；//10.5，11.81，70速度;//9;//11.81v
// D_fx 参考：1.3;//1.3;//1.1;1.01，150速度//1.018，1.0183,12.2v,135速度；//1.013，11.6v,120速度；//1，11.8v,100速度；//1，11.5v,85速度//1，11.81v,70速度
// GKD 参考：0.1;//0.1;//0.1，150速度；//0.1,12.2v,135速度；//0.1，11.012v,120速度//0.1，11.8v,100速度；//0.1，11.5v,85速度；//0.1，11.81v，70速度
// yumao 参考：31，150速度；//30，12.2v,135速度//29，11.6v,120速度//26，11.8v,速度100;//24,11.81v，速度70;25速度85
static TrackPidProfile g_track_pid_profile_normal =
{
    18.8f,  // P_fx//18.07  //19.3,19.5，29.3，31.5
    0.1f,   // P_fx2
    85.5f,   // D_fx//14    //38.5,45.5，160
    0.3f,   // GKD_legacy
    0.11,   // P_gyro，//0.2
    0.05f,   // I_gyro//0.01
    3.5f,   // D_gyro，//3.5
    13.0f,   // gyro_target_scale //11
    32,     // yumao，//28
    0.11f, // Speed_Diffen_xishu：普通巡线差速系数，越大同样转向下左右轮差速越大
    1.0f,  // k_jia//1
    1.0f,   // k_jian//1
    100.0f, // aver_Speed
};

static CurvePidProfile g_track_pid_profile_normal_curve =
{
    27.5f,  // P_fx_curve：普通巡线弯道档 P，默认比直道 P 稍强，U 弯不足时优先调大这里
    105.5f, // D_fx_curve：普通巡线弯道档 D，默认先等于直道 D，防止分段 PID 首次接入改变阻尼手感
    0.13f,  // P_gyro_curve：弯道角速度环 P，默认先等于普通巡线，后续需要弯中更硬再单独调
    0.05f,  // I_gyro_curve：弯道角速度环 I，默认先等于普通巡线，避免满弯切换时积分手感突变
    3.0f,   // D_gyro_curve：弯道角速度环 D，默认先等于普通巡线，后续按弯中抖动再调
    13.0f,  // gyro_target_scale_curve：弯道目标角速度缩放，默认先等于普通巡线
    0.13f,  // Speed_Diffen_xishu_curve：弯道差速系数，先等于当前普通差速系数，避免首次接入突变
    1.0f,   // k_jia_curve：弯道加速侧差速系数，默认沿用普通巡线
    1.1f,   // k_jian_curve：弯道减速侧差速系数，默认沿用普通巡线
    75.0f,  // aver_Speed_curve：普通巡线进入弯道 PID 档后的单独基础速度
    30,     // yumao_curve：普通巡线进入弯道 PID 档后的单独预瞄点
};

static TrackPidProfile g_track_pid_profile_roundabout =
{
    25.5f, // P_fx//20.5
    0.1f,  // P_fx2，0.1
    80.5f,  // D_fx,
    0.1f,  // GKD_legacy
    0.13f,  // P_gyro
    0.01f,  // I_gyro
    3.5f,  // D_gyro
    13.0f, // gyro_target_scale
    29,    // yumao
    0.13f, // Speed_Diffen_xishu：圆环差速系数，单独收口便于和普通巡线分开调
    0.9f,  // k_jia
    1.2f,  // k_jian
    100.0f, // aver_Speed
};

static uint8_t g_active_track_pid_profile = TRACK_PID_PROFILE_NORMAL; // 当前激活的控制参数档：逐飞助手调参时据此决定正在改哪套参数

int fuya_dutyL = 900;
int fuya_dutyR = 900;
volatile int fuya_dutyL1 = 0;
volatile int fuya_dutyR1 = 0;
int fuya_dutyL2 = 0;
int fuya_dutyR2 = 0;
const float eps = 1e-6f;

	#define clip(x,min,max) (x<min?min:(x>max?max:x))

class PIDController
{
public:
    void get_error(void);
};

static void init_imu_sensor()
{
    g_imu_ready = 0;                 // 初始化前先清零状态，防止沿用旧值
    g_gyro_z_snapshot = 0.0f;        // 初始化前先清零角速度快照，保证控制线程读到安全值
    g_yaw_rate_target_snapshot = 0.0f; // 初始化前先清零目标角速度，避免 PIT 启动早于首帧图像时内环读到脏目标值
    g_yaw_rate_target_raw_snapshot = 0.0f; // 平滑前目标同步清零，保证示波器初始显示一致

    const imu_device_type_enum imu_type = imu_dev.init(); // 调用逐飞官方 IMU 库：自动识别 IMU660RA/IMU660RB/IMU963RA
    if(imu_type == DEV_NO_FIND)
    {
        // printf("[imu] init failed, gyro z term disabled\r\n"); // 初始化失败时仅关闭陀螺仪项，不影响整车其余主流程运行
        return;
    }

    g_imu_ready = 1; // 识别到有效 IMU 后才允许 2ms 角速度环读取 Z 轴角速度
    // printf("[imu] init success, type=%d, use gyro_z_raw\r\n", (int)imu_type);
}
// 纯跟踪误差在文件后部定义，这里先声明供前面调试/控制使用
extern float error;

// 先声明，避免 PIDController::get_error 中被 IDE 误报未定义
extern float Lout_MID[50][2];
extern float Rout_MID[50][2];
extern int Lmidnum2;
extern int Rmidnum2;
extern float L_out[100][2];
extern float R_out[100][2];
extern int Lnum2;
extern int Rnum2;
extern int yuanhuan;
extern int shizi;
extern int luzhang;
extern int dir_luzhang; // 路障绕行方向锁存值：1=右绕，-1=左绕，供路障沿边线绕行策略保持方向一致
// 当前真正可用的控制侧在后文定义，这里前向声明给元素调试打印使用
static int get_active_tracking_side();

// ===================== 红块触发/分类调参总入口 =====================
// 后续你自己调红块触发与裁剪，优先只改这一段：
// 1) 先调 ROI 框尺寸（RED_ROI_*）
// 2) 再调触发区域与触发节奏（RED_TRIGGER_* / RED_DETECT_* / RED_INFER_*）
// 3) 最后再调颜色阈值（RED_PURE_*）
// 这样不会误改到后面的状态机和裁剪逻辑。

// ---- ROI 裁剪框参数：决定送入分类模型的原始取图范围 ----
#ifndef RED_EDGE_SCAN_START_Y
#define RED_EDGE_SCAN_START_Y 90  // 红块边缘扫描起始行（单位：像素行，基于 160x120）：分类找红块上沿黑白跳变，路障仍找连边白黑跳变
#endif
#ifndef RED_EDGE_SCAN_X_MIN
#define RED_EDGE_SCAN_X_MIN 50     // 红块边缘扫描最小列（单位：像素列，基于 160x120）：只扫赛道中间区域，降低算力和误检
#endif
#ifndef RED_EDGE_SCAN_X_MAX
#define RED_EDGE_SCAN_X_MAX 110    // 红块边缘扫描最大列（单位：像素列，基于 160x120）：与最小列共同限制扫描宽度
#endif
#ifndef RED_EDGE_SCAN_Y_STEP
#define RED_EDGE_SCAN_Y_STEP 2     // 红块边缘纵向扫描步长（单位：行）：设为 2 每次上跳两行，降低向上找边界的扫描量
#endif
#ifndef RED_EDGE_BLACK_RUN_MIN
#define RED_EDGE_BLACK_RUN_MIN 2   // 边缘连续像素确认长度（单位：像素行）：分类/路障均用于确认白黑跳变后的连续黑点
#endif
#ifndef RED_EDGE_SLOWDOWN_MIN_POINTS
#define RED_EDGE_SLOWDOWN_MIN_POINTS 4 // 红块提前减速最少有效跳变列数（单位：列）：只用于先降速，不直接触发推理
#endif
#ifndef RED_EDGE_TRIGGER_MIN_POINTS
#define RED_EDGE_TRIGGER_MIN_POINTS 7 // 红块正式触发最少有效跳变列数（单位：列）：达到后生成 ROI 并进入现有推理节奏
#endif
#ifndef RED_EDGE_SLOWDOWN_Y_MIN
#define RED_EDGE_SLOWDOWN_Y_MIN 5 // 红块提前减速最小纵坐标（单位：像素行，基于 160x120，y 越大越靠近车）：有效跳变点达到该高度才减速
#endif
#ifndef RED_EDGE_TRIGGER_Y_MIN
#define RED_EDGE_TRIGGER_Y_MIN 50 // 红块正式触发最小纵坐标（单位：像素行，基于 160x120，y 越大越靠近车）
#endif
#ifndef RED_EDGE_FIRST_POINT_SCAN_DOWN
#define RED_EDGE_FIRST_POINT_SCAN_DOWN 20 // 找到第一个有效跳变点后，后续列从该点下方多少行开始扫描（单位：像素行）：减少向上搜索距离但不跳过列遍历
#endif
#ifndef RED_EDGE_REJECT_TRACK_CONNECTED
#define RED_EDGE_REJECT_TRACK_CONNECTED 1 // 红块连接边线排除开关：1=有效红色跳变点贴近当前边线时整块不触发，0=不做边线连接排除
#endif
#ifndef RED_EDGE_TRACK_CONNECT_X_GAP
#define RED_EDGE_TRACK_CONNECT_X_GAP 1 // 红块连接边线横向判定阈值（单位：像素列）：红点与逆透视前原始边线横向距离小于等于该值视为贴边
#endif
#ifndef RED_EDGE_TRACK_CONNECT_Y_GAP
#define RED_EDGE_TRACK_CONNECT_Y_GAP 3 // 红块连接边线纵向判定阈值（单位：像素行）：只比较候选红点附近的边线点，避免远处边线误排除
#endif
#ifndef SAVE_RED_TRIGGER_FULL_FRAME_ONCE
#define SAVE_RED_TRIGGER_FULL_FRAME_ONCE 0 // 整帧备份开关：1=首次红块 ROI 生成时保存当前 320x240 BGR 原图，0=关闭落盘避免影响实时性
#endif

#ifndef RED_TRIGGER_FULL_FRAME_SAVE_PATH
#define RED_TRIGGER_FULL_FRAME_SAVE_PATH "/home/root/red_trigger_full_frame.bmp" // 整帧备份路径：保存红块触发裁剪成功同帧的摄像头原图，便于核对上位机显示与板端原图差异
#endif

#ifndef RED_ROI_BOX_W
#define RED_ROI_BOX_W 25           // 红块触发 ROI 宽度（像素，基于 160x120 调参口径；320 原图裁剪时自动乘 2）
#endif
#ifndef RED_ROI_BOX_H
#define RED_ROI_BOX_H 18           // 红块触发 ROI 高度（像素，基于 160x120 调参口径；320 原图裁剪时自动乘 2）
#endif
#ifndef RED_ROI_BOTTOM_MARGIN
#define RED_ROI_BOTTOM_MARGIN 0    // ROI 底边不再上移，直接贴当前红块拟合边（基于 160x120 调参口径）
#endif
#ifndef RED_ROI_CENTER_X_OFFSET
#define RED_ROI_CENTER_X_OFFSET 0  // ROI 横向中心偏移（像素，基于 160x120）：正值整体右移，负值整体左移，用于修正目标在框内偏一边
#endif
// ---- 触发节奏参数：决定红块出现多久才触发、多久做一次检测/推理 ----
#ifndef RED_TRIGGER_MIN_FRAMES
#define RED_TRIGGER_MIN_FRAMES 1   // 红块连续出现触发帧数：设为 1 让红块确认后立刻进入准备态和推理，减少高速下冲过目标后才绕行
#endif
#ifndef RED_LOST_CONFIRM_FRAMES
#define RED_LOST_CONFIRM_FRAMES 2  // 红块连续丢失确认次数（按红块检测周期）：防止单次抖动就把 ROI 框和推理锁打掉
#endif
#ifndef RED_INFER_EVERY_N
#define RED_INFER_EVERY_N 1        // 触发后每 N 帧推理一次：设为 1 让 ROI 有效后立即推理，避免分类结果晚到
#endif

// ---- 纯红颜色阈值：决定哪些像素会被视为“定位红块” ----
#ifndef RED_PURE_R_MIN
#define RED_PURE_R_MIN 120         // 红块最小 R 通道阈值：基础 RGB 三通道独立判断的 R 下限
#endif
#ifndef RED_PURE_G_MAX
#define RED_PURE_G_MAX 80          // 红块最大 G 通道阈值：基础 RGB 三通道独立判断的 G 上限
#endif
#ifndef RED_PURE_B_MAX
#define RED_PURE_B_MAX 80          // 红块最大 B 通道阈值：基础 RGB 三通道独立判断的 B 上限
#endif
#ifndef RED_DETECT_EVERY_N
#define RED_DETECT_EVERY_N 1       // 红块检测降频周期：设为 1 每帧检测，优先保证绕行触发时机，不再为省算力牺牲反应速度
#endif

// 轻量级预处理开关，保持 10ms 周期预算
#ifndef FAST_PREPROCESS
#define FAST_PREPROCESS 0
#endif

#ifndef ASSISTANT_IP
#define ASSISTANT_IP "192.168.137.1"
#endif
#ifndef ASSISTANT_PORT
#define ASSISTANT_PORT 8086
#endif
#ifndef ASSISTANT_ENABLE_TX
#define ASSISTANT_ENABLE_TX   0 // 旧兼容开关：默认作为 TCP 图传开关的初始值，示波器和调参已拆到无线串口
#endif
#ifndef ASSISTANT_TCP_IMAGE_ENABLE
#define ASSISTANT_TCP_IMAGE_ENABLE ASSISTANT_ENABLE_TX // TCP 图传开关：1=启用 TCP 图传，0=关闭 TCP 图传链路；调参固定走无线串口
#endif
#ifndef ASSISTANT_SCOPE_UART_ENABLE
#define ASSISTANT_SCOPE_UART_ENABLE 0 // 无线串口示波器开关：1=主循环每帧通过串口发送一次波形，0=关闭示波器发送；不再通过 TCP 发示波器
#endif
#ifndef ASSISTANT_SCOPE_UART_DEVICE
#define ASSISTANT_SCOPE_UART_DEVICE "/dev/ttyS1" // 无线串口设备节点：ttyS0 通常是系统调试串口，默认使用 ttyS1
#endif
#ifndef ASSISTANT_SCOPE_UART_BAUD
#define ASSISTANT_SCOPE_UART_BAUD 115200 // 无线串口波特率：按当前无线串口配置使用 115200，PC 逐飞助手需保持一致
#endif
#ifndef ASSISTANT_RETRY_TICKS
#define ASSISTANT_RETRY_TICKS 500
#endif

#ifndef ASSISTANT_SEND_INTERVAL_TICKS
#define ASSISTANT_SEND_INTERVAL_TICKS 5   // 图传节流周期：20*5ms=100ms（当前控制周期下约10fps）
#endif

#ifndef ASSISTANT_TX_COLOR_ENABLE
#define ASSISTANT_TX_COLOR_ENABLE 0      // 图传模式开关：0=160x120 缩放彩图+彩色边线，1=320x240 原彩图+红色识别框
#endif

#ifndef RED_TRIGGER_BEEP_HOLD_FRAMES
#define RED_TRIGGER_BEEP_HOLD_FRAMES 8    // 红块达到触发阈值后的蜂鸣器保持帧数：按图像帧递减，值越大报警声越长
#endif
#ifndef RED_TRIGGER_PID_BRAKE_DEBUG
#define RED_TRIGGER_PID_BRAKE_DEBUG 0     // 红块触发 PID 刹停调试开关：1=蜂鸣时锁定目标速度为 0 并让速度环主动压速，调试结束必须改回 0
#endif
#ifndef NORMAL_SEARCH_START_ROW
#define NORMAL_SEARCH_START_ROW 30        // 普通主搜线起始行（单位：图像行）：默认从第 30 行开始，保持原有巡线视野
#endif
#ifndef LUZHANG_BEEP_HOLD_FRAMES
#define LUZHANG_BEEP_HOLD_FRAMES 10       // 路障首次确认时的蜂鸣器保持帧数（单位：图像帧）：用于区分普通循迹和路障状态切入
#endif
#ifndef BEEP_ELEMENT_PRINT_ENABLE
#define BEEP_ELEMENT_PRINT_ENABLE 1       // 蜂鸣器元素中文打印开关：1=蜂鸣触发时打印判断到的元素，0=只响不打印
#endif
#ifndef ROUND2_ERROR_PRINT_ENABLE
#define ROUND2_ERROR_PRINT_ENABLE 0       // 圆环2方向误差中文打印开关：1=低频打印圆环方向、控制侧和最终误差，0=关闭打印
#endif
#ifndef ROUND2_ERROR_PRINT_INTERVAL
#define ROUND2_ERROR_PRINT_INTERVAL 10    // 圆环2误差打印间隔（单位：图像帧）：越小越密集，过小会刷屏影响实时性
#endif
#ifndef RED_SLOWDOWN_PRINT_ENABLE
#define RED_SLOWDOWN_PRINT_ENABLE BEEP_ELEMENT_PRINT_ENABLE // 红块提前减速中文打印开关：默认跟随蜂鸣器元素打印开关，1=打印触发阈值和实际减速结果
#endif
#ifndef LUZHANG_RED_CONNECTED_Y_MIN
#define LUZHANG_RED_CONNECTED_Y_MIN 30    // 路障红色连边线最小纵坐标（单位：像素行，基于 160x120）：只有 y>该值才允许进路障
#endif

#undef TRACK_ARRAY_DEBUG
#define TRACK_ARRAY_DEBUG 0                // 强制关闭边线数组调试打印：避免被外部宏重新打开后再次刷终端

#ifndef TRACK_ARRAY_DEBUG_INTERVAL
#define TRACK_ARRAY_DEBUG_INTERVAL 30      // 边线数组打印间隔（按主循环帧计数）
#endif

#ifndef TRACK_ARRAY_DEBUG_MAX_POINTS
#define TRACK_ARRAY_DEBUG_MAX_POINTS 20    // 单个数组最多打印的点数，防止终端刷爆
#endif

#ifndef EDGE_SEED_KEEP_MISS_FRAMES
#define EDGE_SEED_KEEP_MISS_FRAMES 2       // 起始点记忆保留帧数：连续丢失超过该值后清掉上一帧种子，避免单侧坏种子长期拖偏另一侧搜索
#endif

#ifndef EDGE_SEED_PAIR_MIN_X_GAP
#define EDGE_SEED_PAIR_MIN_X_GAP 35        // 左右起点最小横向距离（单位：像素，160x120 坐标）：小于该值时整对起点上移 10 行重搜
#endif

#undef ELEMENT_STATE_DEBUG
#define ELEMENT_STATE_DEBUG 0              // 强制关闭元素状态调试打印：保持主循环终端安静，不影响元素判定本身

#ifndef ELEMENT_STATE_DEBUG_INTERVAL
#define ELEMENT_STATE_DEBUG_INTERVAL 20    // 元素判定打印间隔（按主循环帧计数）
#endif

#undef ASSISTANT_DEBUG_PRINT
#define ASSISTANT_DEBUG_PRINT 0            // 强制关闭上位机发送统计打印：仅保留图传/波形功能，不输出发送日志

#ifndef SHIZI_CONFIRM_FRAMES
#define SHIZI_CONFIRM_FRAMES 2             // 十字确认帧数：连续满足 3 帧才切入十字，避免单侧丢线误触发
#endif

#undef MOTOR_DEBUG_PRINT
#define MOTOR_DEBUG_PRINT    0            // 电机驱动调试打印开关：1=打印速度目标、编码器、PWM、方向脚和出界状态，0=关闭控制回调刷屏日志

#ifndef MOTOR_DIR_FORWARD_LEVEL
#define MOTOR_DIR_FORWARD_LEVEL 1
#endif

#ifndef MOTOR_DIR_REVERSE_LEVEL
#define MOTOR_DIR_REVERSE_LEVEL 0
#endif

#ifndef MOTOR_DIR_FORWARD_LEVER
#define MOTOR_DIR_FORWARD_LEVER 0
#endif

#ifndef MOTOR_DIR_REVERSE_LEVER
#define MOTOR_DIR_REVERSE_LEVER 1
#endif

#ifndef MOTOR_PWM_START_BIAS
#define MOTOR_PWM_START_BIAS 0
#endif

uint8_t g_speed_loop_feedforward_enable = 1; // 速度环前馈开关：1=在 PID 输出外叠加目标速度前馈，0=完全回到纯 PID 输出；只作用于电机输出阶段
int g_speed_loop_feedforward_start_pwm = 800; // 速度环起转基础 PWM（单位：PWM 占空比计数）：目标速度非零时先给这部分跨过电机死区，过大容易起步冲
float g_speed_loop_feedforward_gain = 10.0f; // 速度环速度前馈系数（单位：PWM/速度指令）：按目标速度线性补偿，值越大上升沿越快但越容易超调
int g_speed_loop_feedforward_max_pwm = 1500; // 速度环前馈最大 PWM（单位：PWM 占空比计数）：限制前馈总量，避免高速目标下前馈直接把车推出去
float g_speed_loop_feedforward_deadband = 1.0f; // 速度环前馈目标死区（单位：编码器计数/2ms）：目标速度绝对值小于该值时不加前馈，保证停车干净

// 控制相关变量
int xunxian_dir = 0;
//PIDController pid;
// incremental_pid 全局实例在 pid.cpp 中定义（此处不要重复定义）
//Config config;
int speed_base=9800;

float aver_Speed = 1;//85.0f; // 默认巡航目标速度（2ms 编码器计数/控制周期），联调电机时避免占空比过小
float speed_act;           // 速度环目标输入（当前代码中作为目标速度使用）
float temp_stop = 0;
float Speed_Diffen_xishu =0.13;// 运行时普通差速系数缓存：调参入口在 g_track_pid_profile_normal / g_track_pid_profile_roundabout
float Speed_Goal = 0;//150.0f;         // 目标速度基准
float Speed_Goal_l = 0.0f;         // 左轮目标速度
float Speed_Goal_r = 0.0f;         // 右轮目标速度
int fuya_start = 0;//负压启动标志位
int tuxiang_start = 1;//视觉处理启动标志位（默认开启，便于电机联调）
static uint8_t key1_last = 1;
static uint8_t key2_last = 1;

static TrackPidProfile* get_track_pid_profile(uint8_t profile_id)
{
    if(profile_id == TRACK_PID_PROFILE_ROUNDABOUT)
    {
        return &g_track_pid_profile_roundabout; // 圆环档：单独保留一套低速/短预瞄/不同差速分配参数
    }
    return &g_track_pid_profile_normal; // 其余情况默认都回到普通巡线档，避免状态机中间态沿用错误参数
}

static void apply_track_pid_profile(uint8_t profile_id)
{
    TrackPidProfile* profile = get_track_pid_profile(profile_id); // 根据状态机当前档位取出目标参数集
    if(profile == nullptr)
    {
        return;
    }

    g_active_track_pid_profile = profile_id; // 记录当前激活档位：逐飞助手在线调参时据此写入对应参数集
    P_fx = profile->P_fx; // 方向外环 P：每帧根据当前档位刷新，避免状态机切换后沿用上一元素参数
    P_fx2 = profile->P_fx2; // 方向外环二次项：与当前档位一并刷新，保持误差非线性增益一致
    D_fx = profile->D_fx; // 方向外环 D：与当前档位一并刷新，保证外环阻尼随元素策略切换
    P_fx_curve = g_track_pid_profile_normal_curve.P_fx_curve; // 普通巡线弯道 P：分段 PID 只允许普通巡线使用，圆环不读取该档
    D_fx_curve = g_track_pid_profile_normal_curve.D_fx_curve; // 普通巡线弯道 D：P/D 平滑过渡时作为目标值
    Speed_Diffen_xishu_curve = g_track_pid_profile_normal_curve.Speed_Diffen_xishu_curve; // 普通巡线弯道差速系数：满弯滞回打开后使用
    k_jia_curve = g_track_pid_profile_normal_curve.k_jia_curve; // 普通巡线弯道加速侧差速系数：满弯滞回打开后使用
    k_jian_curve = g_track_pid_profile_normal_curve.k_jian_curve; // 普通巡线弯道减速侧差速系数：满弯滞回打开后使用
    P_gyro_curve = g_track_pid_profile_normal_curve.P_gyro_curve; // 普通巡线弯道角速度环 P：满弯滞回打开后硬切使用
    I_gyro_curve = g_track_pid_profile_normal_curve.I_gyro_curve; // 普通巡线弯道角速度环 I：满弯滞回打开后硬切使用
    D_gyro_curve = g_track_pid_profile_normal_curve.D_gyro_curve; // 普通巡线弯道角速度环 D：满弯滞回打开后硬切使用
    gyro_target_scale_curve = g_track_pid_profile_normal_curve.gyro_target_scale_curve; // 普通巡线弯道目标角速度缩放：满弯滞回打开后硬切使用
    aver_Speed_curve = g_track_pid_profile_normal_curve.aver_Speed_curve; // 普通巡线弯道基础速度：弯道 PID 档激活后替代普通 aver_Speed
    yumao_curve = g_track_pid_profile_normal_curve.yumao_curve; // 普通巡线弯道预瞄点：弯道 PID 档激活后替代普通 yumao
    GKD = profile->GKD_legacy; // 旧 GKD 仅同步为当前档位记录值：便于回看历史参数，不参与新的三级串级控制
    P_gyro = profile->P_gyro; // 角速度环 P：切换到当前档位的中环主增益
    I_gyro = profile->I_gyro; // 角速度环 I：切换到当前档位的中环积分增益
    D_gyro = profile->D_gyro; // 角速度环 D：切换到当前档位的中环微分增益
    gyro_target_scale = profile->gyro_target_scale; // 目标角速度缩放：确保外环输出量纲与当前档位中环匹配
    yumao = profile->yumao; // 预瞄点行号：元素切换时同步切到该档位预瞄距离
    Speed_Diffen_xishu = profile->Speed_Diffen_xishu; // 普通差速系数：跟随普通巡线/圆环档位刷新，避免调参入口分散
    k_jia = profile->k_jia; // 差速分配系数 k_jia：保持当前档位左右轮补偿手感一致
    k_jian = profile->k_jian; // 差速分配系数 k_jian：保持当前档位左右轮补偿手感一致
    aver_Speed = profile->aver_Speed; // 基础巡航速度：当前档位下默认送入速度环的目标速度
}

static uint8_t select_track_pid_profile_for_frame()
{
    if((xunji_pid == 0) && (yuanhuan_pid == 1))
    {
        return TRACK_PID_PROFILE_ROUNDABOUT; // 圆环控制生效时切到圆环参数档
    }
    return TRACK_PID_PROFILE_NORMAL; // 其他状态统一回普通巡线档，避免遗漏某个状态分支后参数悬空
}

static inline bool is_assistant_control_tune_mode()
{
    return (g_assistant_disconnect_direction_outer != 0) || (g_assistant_speed_loop_tune_enable != 0); // 控制单调总状态：角速度环单调或速度环单调都不应被图像元素状态机打断
}

// 逐飞助手在线调参绑定关系：
// ch1=P_fx1, ch2=I_fx1, ch3=D_fx1, ch4=P_gyro, ch5=I_gyro, ch6=D_gyro, ch7=yaw_target_manual, ch8=speed_target_manual
// 当前单独联调角速度环时，ch7 直接作为手动目标角速度；允许正负双向调节，不再经过方向外环。
// 当前单独联调速度环时，先把 g_assistant_speed_loop_tune_enable 置 1，再用 ch8 下发手动目标速度。
struct AssistantPidParamBinding
{
    uint8_t channel_index;   // 参数通道索引（0 基，下发通道号 = channel_index + 1）
    float* target_value;     // 目标参数地址：收到新值后直接写入这个变量
    float* mirror_value;     // 镜像参数地址：用于把左右轮速度环保持同一组参数，空指针表示无镜像变量
    const char* param_name;  // 参数名称：用于终端打印，方便确认是哪一路被改动
    float min_value;         // 参数允许的最小值：防止上位机误发极端值导致小车失控
    float max_value;         // 参数允许的最大值：与主流程量纲匹配，避免越界
};

static float clamp_assistant_param(float value, float min_value, float max_value)
{
    if(value < min_value)
    {
        return min_value;
    }
    if(value > max_value)
    {
        return max_value;
    }
    return value;
}

static void poll_and_apply_assistant_pid_params()
{
    // 串口调参模式：逐飞助手参数包固定从无线串口读入，解析后仍写入 seekfree_assistant_parameter[]。
    // TCP 链路只保留图传用途，避免图传和调参抢逐飞助手全局回调。
    if(!seekfree_assistant_uart_scope::ready())
    {
        seekfree_assistant_uart_scope::init(ASSISTANT_SCOPE_UART_DEVICE, ASSISTANT_SCOPE_UART_BAUD);
    }
    if(!seekfree_assistant_uart_scope::ready())
    {
        return; // 串口未打开时不解析参数，避免读空回调造成误判
    }
    seekfree_assistant_data_analysis();

#if (1 == SEEKFREE_ASSISTANT_SET_PARAMETR_ENABLE)
    static bool channel_map_printed = false; // 通道映射只打印一次，避免主循环反复刷屏
    if(!channel_map_printed)
    {
        channel_map_printed = true;
        //printf("[串口调参] 通道映射: ch1=P_fx1 ch2=I_fx1 ch3=D_fx1 ch4=P_gyro ch5=I_gyro ch6=D_gyro ch7=yaw_target_manual ch8=speed_target_manual\n");
    }

    AssistantPidParamBinding bindings[] =
    {
        {0, &P_fx1,  &P_fx3,  "P_fx1",  0.0f, 30.0f}, // 速度环 P：左右轮统一使用同一组比例增益，避免只改一侧后整车跑偏
        {1, &I_fx1,  &I_fx3,  "I_fx1",  0.0f, 10.0f}, // 速度环 I：左右轮统一积分增益，当前默认值已经到 4，因此上限放宽到 10
        {2, &D_fx1,  &D_fx3,  "D_fx1",  0.0f, 30.0f}, // 速度环 D：左右轮统一微分增益，方便整组联调
        {3, &P_gyro, nullptr, "P_gyro", 0.0f, 10.0f}, // 角速度环 P：目标角速度误差到 steer 的主增益
        {4, &I_gyro, nullptr, "I_gyro", 0.0f, 5.0f},  // 角速度环 I：消除持续角速度静差，默认关闭，联调时小步增加
        {5, &D_gyro, nullptr, "D_gyro", 0.0f, 10.0f}, // 角速度环 D：抑制角速度环快速振荡
        {6, &g_assistant_yaw_rate_target, nullptr, "yaw_target_manual", -10000.0f, 10000.0f}, // 手动目标角速度输入上限：单调角速度环时直接替代方向外环输出，当前仅放宽上位机手动给定范围，不改后级角速度环输出限幅
        {7, &g_assistant_speed_loop_target, nullptr, "speed_target_manual", -150.0f, 150.0f}, // 手动目标速度输入上限：单调速度环时作为左右轮同目标速度，单位沿用 speed_act 的编码器计数/控制周期口径
    };

    const int binding_count = (int)(sizeof(bindings) / sizeof(bindings[0])); // 当前启用的在线调参通道数量
    for(int i = 0; i < binding_count; i++)
    {
        AssistantPidParamBinding& binding = bindings[i]; // 当前通道与目标参数的绑定关系
        if(binding.channel_index >= SEEKFREE_ASSISTANT_SET_PARAMETR_COUNT)
        {
            continue;
        }
        if(!seekfree_assistant_parameter_update_flag[binding.channel_index])
        {
            continue;
        }

        const float raw_value = seekfree_assistant_parameter[binding.channel_index]; // 逐飞助手下发的原始参数值
        const float limited_value = clamp_assistant_param(raw_value, binding.min_value, binding.max_value); // 限幅后的安全值
        TrackPidProfile* active_profile = get_track_pid_profile(g_active_track_pid_profile); // 当前激活参数档：角速度环参数需要同时写回档位，否则下一帧会被 apply_track_pid_profile() 覆盖回旧值
        *binding.target_value = limited_value;
        if(binding.mirror_value != nullptr)
        {
            *binding.mirror_value = limited_value; // 左右轮速度环参数联动写回：保证当前工程双轮速度环仍保持同一套参数
        }
        if(active_profile != nullptr)
        {
            if(binding.channel_index == 3)
            {
                active_profile->P_gyro = limited_value; // ch4 调角速度环 P 时同步写回当前档位参数集：避免下一帧被参数档覆盖
            }
            else if(binding.channel_index == 4)
            {
                active_profile->I_gyro = limited_value; // ch5 调角速度环 I 时同步写回当前档位参数集：保持在线调参结果可持续生效
            }
            else if(binding.channel_index == 5)
            {
                active_profile->D_gyro = limited_value; // ch6 调角速度环 D 时同步写回当前档位参数集：避免被普通/圆环档重新装载
            }
        }
        seekfree_assistant_parameter_update_flag[binding.channel_index] = 0; // 清除更新标志，避免同一包被重复应用

        printf("[串口调参] ch%d %s=%.3f", binding.channel_index + 1, binding.param_name, limited_value);
        if(limited_value != raw_value)
        {
            printf(" (raw=%.3f, clipped)", raw_value);
        }
        printf("\n");
    }
#endif
}

static void send_assistant_scope_uart_once()
{
#if ASSISTANT_SCOPE_UART_ENABLE
    // 主循环波形发送：每完成一帧图像/策略/速度决策后发一次完整通道包，避免 2ms 电机中断里做串口 IO 影响内环实时性。
    if(!seekfree_assistant_uart_scope::ready())
    {
        seekfree_assistant_uart_scope::init(ASSISTANT_SCOPE_UART_DEVICE, ASSISTANT_SCOPE_UART_BAUD);
    }
    if(!seekfree_assistant_uart_scope::ready())
    {
        return; // 串口未打开时直接跳过本帧波形发送，主流程继续跑车
    }

    // 固定 8 通道包：左右实际速度、左右目标速度、图像误差、当前角速度、平滑后目标角速度、平滑前目标角速度。
    float ch[] = {
        (float)incremental_pid.encoder_left,
        (float)incremental_pid.encoder_right,
        (float)incremental_pid.Speed_Goal_l,
        (float)incremental_pid.Speed_Goal_r,
        (float)incremental_pid.pwml,
        (float)incremental_pid.pwmr,
       // (float)g_error_snapshot,
        (float)g_gyro_z_snapshot,
        (float)g_yaw_rate_target_snapshot,
        //(float)g_yaw_rate_target_raw_snapshot,
    };
    seekfree_assistant_uart_scope::send_oscilloscope(ch, 8);
#endif
}

    zf_driver_gpio motor_dir_1 (ZF_GPIO_MOTOR_1);
    zf_driver_gpio motor_dir_2 (ZF_GPIO_MOTOR_2);
    zf_driver_pwm motor_pwm_1 (ZF_PWM_MOTOR_1);
    zf_driver_pwm motor_pwm_2 (ZF_PWM_MOTOR_2);
    zf_driver_pwm esc_pwm_1 (ZF_PWM_ESC_1);
    zf_driver_pwm esc_pwm_2 (ZF_PWM_SERVO_1);
    //zf_driver_pwm esc_pwm_2 (ZF_PWM_ESC_2);
    //zf_driver_pwm servo_pwm (ZF_PWM_SERVO_1);
    zf_driver_gpio key_1(ZF_GPIO_KEY_1);
    zf_driver_gpio key_2(ZF_GPIO_KEY_2);   
    zf_driver_gpio key_3(ZF_GPIO_KEY_3);
    zf_driver_gpio key_4(ZF_GPIO_KEY_4);  
    zf_driver_gpio beep(ZF_GPIO_BEEP);
    zf_driver_pit pit_timer_direction;
    zf_driver_pit pit_timer_inner;

    zf_driver_encoder encoder_dir_1(ZF_ENCODER_DIR_1);
    zf_driver_encoder encoder_dir_2(ZF_ENCODER_DIR_2);

    struct pwm_info motor_1_pwm_info;
    struct pwm_info motor_2_pwm_info;
    //struct pwm_info servo_pwm_info;
    struct pwm_info esc_1_info;
    struct pwm_info esc_2_info;

    #define MOTOR1_DUTY_MAX    (motor_1_pwm_info.duty_max)       
    #define MOTOR2_DUTY_MAX    (motor_2_pwm_info.duty_max)        

    // 控制参数和状态变量
float current_angle = 40;  // 舵机打角变量,舵机初始角度值
float Det_True = 0.0;      // 偏差值，车身横向偏移
float time_lock;           // 时间锁
float dajiao;              // 打角值，输出舵机角度值
int wan_cnt = 0;          // 弯道计数
float setPoint = 0.0;     // 设定点
float show_flag;          // 显示标志
float nts_flag;           // NTS标志，识别非赛道区域标志位
int Road_flag = 0;        // 道路标志

// 显示相关定义
const int DISPLAY_HEIGHT = 120;//高度：保留给最长白列搜索等图像索引计算使用


// 在全局变量区域添加
std::atomic<bool> should_exit{ false };  // 程序退出标志

static void update_main_image_fps_stat()
{
    using steady_clock = std::chrono::steady_clock; // 单调时钟：避免系统时间跳变导致 fps 统计抖动
    static steady_clock::time_point last_tick = steady_clock::now(); // 上一次输出 fps 的时间戳
    static uint32 frame_count = 0;                                   // 当前统计窗口内累计完成的主循环图像帧数

    frame_count++;                                                   // 每完成一次主循环图像处理，就累计 1 帧
    const steady_clock::time_point now = steady_clock::now();        // 当前时间戳
    const uint32 elapsed_ms = (uint32)std::chrono::duration_cast<std::chrono::milliseconds>(now - last_tick).count(); // 距上次输出已过去的时间
    if(elapsed_ms >= 1000)
    {
        g_main_image_fps = (elapsed_ms > 0) ? (1000.0f * (float)frame_count / (float)elapsed_ms) : 0.0f; // 过去一段时间内的平均整帧处理速度
        //printf("[img_fps] %.1f 帧/秒\r\n", g_main_image_fps);                                              // 主图像处理帧率打印：每秒输出一次整套图像主流程实际完成帧数，便于判断红块检测是否拖慢
        frame_count = 0;                                              // 清零计数器，开始下一秒窗口统计
        last_tick = now;                                              // 更新时间基准
    }
}

static int apply_motor_start_bias_signed(int pwm_signed, float wheel_goal_speed)
{
    if(!g_speed_loop_feedforward_enable ||
       ((wheel_goal_speed > -g_speed_loop_feedforward_deadband) && (wheel_goal_speed < g_speed_loop_feedforward_deadband)))
    {
        return pwm_signed; // 前馈关闭或目标速度接近 0 时不叠加补偿，停车逻辑保持干净
    }

    float goal_abs = wheel_goal_speed;
    if(goal_abs < 0.0f)
    {
        goal_abs = -goal_abs; // 目标速度绝对值：前馈幅值只看速度大小，方向由后面的符号决定
    }
    float feedforward_pwm = (float)g_speed_loop_feedforward_start_pwm + g_speed_loop_feedforward_gain * goal_abs + (float)MOTOR_PWM_START_BIAS;
    if(feedforward_pwm < 0.0f)
    {
        feedforward_pwm = 0.0f; // 参数异常时不允许前馈反向扣输出，避免和方向判断互相打架
    }
    if((g_speed_loop_feedforward_max_pwm > 0) && (feedforward_pwm > (float)g_speed_loop_feedforward_max_pwm))
    {
        feedforward_pwm = (float)g_speed_loop_feedforward_max_pwm; // 前馈上限：目标速度很高时仍由 PID 负责剩余输出
    }
    const int feedforward_signed = (int)(feedforward_pwm + 0.5f); // 前馈整数化：最终 PWM 接口只接受整数占空比计数

    if(wheel_goal_speed > 0.0f)
    {
        return pwm_signed + feedforward_signed; // 正转叠加前馈：PID 只修误差，前馈负责先跨死区和补基础转速
    }
    if(wheel_goal_speed < 0.0f)
    {
        return pwm_signed - feedforward_signed; // 反转对称叠加前馈：保持前后方向控制力度一致
    }

    return pwm_signed;
}

//图像处理和负压的开启按键
void key_set()
{
    uint8_t key1 = key_1.get_level();
    uint8_t key2 = key_2.get_level();
    //uint8_t key3 = key_3.get_level();
    //uint8_t key4 = key_4.get_level();
    if(!key1 && key1_last)
    {
      //  system_delay_ms(1000);
        tuxiang_start += 1;//可能是状态机
    }
    if(!key2 && key2_last)
    {
        //system_delay_ms(1000);
        fuya_start += 1;
    }
    key1_last = key1;
    key2_last = key2;
}
// 函数声明
//uint8 Get_Threshold(uint8* image);
//void ImagePerspective_Init(void);
//void speed_dif_jun(void);
//void motor_control_thread_entry(void);
//void servo_control_thread_entry(void);
//bool initCamera(void);//初始化摄像头
//void ImageProcess(PIDController& pid);
//void Speed_juecez(void);//根据赛道状态调整速度
//void ZhiWan_Judge_yuanduan(void);//远端是直或弯道的判断

void esc_control_callback(void)
{
    esc_pwm_1.set_duty(500);
}
//电机控制
void motor_control_callback1()
{
    if(g_runtime_shutdown_requested)
    {
        clean_frame(); // 测试回调收到退出请求后也立刻清零输出：避免你临时切回 callback1 时 stop 行为退化
        return;
    }
    motor_dir_1.set_level(1);
    motor_dir_2.set_level(1);
   // motor_pwm_1.set_duty(4000);//左电机占空比

    //motor_pwm_2.set_duty(4000);//右电机占空比
    motor_pwm_2.set_duty(4000);//右电机占空比
   // printf("占空比设置完成");
}
void direction_control_callback()
{
    if(g_runtime_shutdown_requested)
    {
        g_yaw_rate_target_snapshot = 0.0f; // 退出流程中直接清掉目标角速度：避免 8ms 外环在 stop 尾拍继续留下差速目标
        g_yaw_rate_target_raw_snapshot = 0.0f; // 平滑前目标同步清零，避免示波器 ch8 残留上一帧原始目标
        frame_ready = 0;                   // 退出流程中不再尝试图传：避免 stop 时还触发调试发送链
        return;
    }
    update_direction_outer_loop_8ms(); // 8ms 方向外环：图像偏差只在这里转换成目标角速度，不再直接参与 2ms 内环差速输出
#if ASSISTANT_TCP_IMAGE_ENABLE
    static bool dbg_ok = false; // 上位机 TCP 就绪标志：图传改到 8ms 方向环后，连接与图像发送统一放在外环处理，减少对 2ms 波形观察的干扰
    static int retry_ms_accum = 0; // 重连节流毫秒累计器：继续按原 5ms 口径换算，避免当前 8ms 外环下重连过频
    if(!dbg_ok)
    {
        retry_ms_accum += 8; // 图传现在跟随 8ms 方向环节拍累计：不再占用 2ms 电机内环时间
        if(retry_ms_accum >= (ASSISTANT_RETRY_TICKS * 5))
        {
            retry_ms_accum = 0;
            dbg_ok = seekfree_assistant_tcp_debug::init(ASSISTANT_IP, ASSISTANT_PORT);
        }
    }

    if(dbg_ok && frame_ready)
    {
        static int send_interval_ms_accum = 0; // 图传节流毫秒累计器：图传搬到方向环后仍保持原 5ms 参数口径，避免发送频率手感突变
        static uint32 send_ok_count = 0;
        static uint32 send_fail_count = 0;
        static uint32 image_send_fail_reason_tick = 0; // 图传失败原因打印节流计数器：低频输出即可定位问题，避免终端再次刷屏
#if ASSISTANT_DEBUG_PRINT
        static uint32 send_diag_tick = 0;
#endif
        send_interval_ms_accum += 8; // 当前方向外环为 8ms，这里同步按真实时间累计图传节拍
        if(send_interval_ms_accum < (ASSISTANT_SEND_INTERVAL_TICKS * 5))
        {
            return;
        }
        send_interval_ms_accum = 0;
        frame_ready = 0;
        bool image_sent = false;
        const char* image_send_path = "none"; // 本次实际尝试发送的图像来源：用于失败时快速定位是原图、彩色调试图还是灰度调试图出问题

#if ASSISTANT_TX_COLOR_ENABLE
        if(!debug_tx_color_frame.empty())
        {
            image_send_path = "debug_color_rgb565";
            image_sent = seekfree_assistant_tcp_debug::send_rgb565_320x240(debug_tx_color_frame); // 彩色图传发送 320x240 原图，便于直接观察识别 ROI
        }
#else
        if(!debug_tx_color_frame.empty())
        {
            image_send_path = "debug_track_rgb565";
            image_sent = seekfree_assistant_tcp_debug::send_rgb565_160x120(debug_tx_color_frame); // 160x120 缩放彩图，图像自身承载彩色边线/中线
        }
#endif

        if(!image_sent && !compressed.empty())
        {
            image_send_path = "fallback_compressed_gray";
            image_sent = seekfree_assistant_tcp_debug::send_gray_160x120(compressed);
        }
        (void)image_send_path;
        if(image_sent)
        {
            send_ok_count++;
        }
        else
        {
            send_fail_count++;
            if((++image_send_fail_reason_tick % 10) == 0)
            {
                // printf("[assistant] image_send_failed path=%s reason=%s phase=%s errno=%d remain=%u comp=%d color=%d gray=%d\r\n",
                       // image_send_path,
                       // seekfree_assistant_tcp_debug::get_last_send_fail_reason_string(),
                       // seekfree_assistant_tcp_debug::get_last_send_fail_phase_string(),
                       // seekfree_assistant_tcp_debug::g_last_send_errno,
                       // (unsigned)seekfree_assistant_tcp_debug::g_last_send_remain,
                       // !compressed.empty(),
                       // !debug_tx_color_frame.empty(),
                       // !debug_tx_frame.empty());
            }
        }

        // 图传失败低频提示：便于排查上位机无图像问题
#if ASSISTANT_DEBUG_PRINT
        if(!image_sent)
        {
            static int image_send_fail_tick = 0; // 图传失败打印节流计数器
            if((++image_send_fail_tick % 50) == 0)
            {
                // printf("[assistant] image_send_failed comp=%d color=%d gray=%d\n",
                       // !compressed.empty(),
                       // !debug_tx_color_frame.empty(),
                       // !debug_tx_frame.empty());
            }
        }
        if((++send_diag_tick % 50) == 0)
        {
            // printf("[assistant] send_ok=%u send_fail=%u frame_ready=%d\n",
                   // send_ok_count, send_fail_count, frame_ready);
        }
#endif
    }
#endif
}
void motor_control_callback()
{
    if(g_runtime_shutdown_requested)
    {
        clean_frame(); // 收到退出请求后 2ms 内环直接清零输出：缩短服务 stop 到 PWM 真正归零之间的窗口
        return;
    }
    
    esc_pwm_1.set_duty(fuya_dutyL1); // 负压 PWM 通过电调1输出：复用现有 speed_juece() 的 0/600 结果，停车时自动停负压，两路继续共用这一条 PWM
    esc_pwm_2.set_duty(fuya_dutyR1);
    // 当前 2ms 内环控制周期读取一次 IMU Z 轴角速度原始值：
    // 这里只保留“这一拍正在转多快”，供角速度环直接闭环，不再回到方向外环里做旧式阻尼。
     g_gyro_z_snapshot = g_imu_ready ? (float)imu_dev.get_gyro_z() : 0.0f;

    // duty_max 延迟校验标志：确保百分比分母已正确读取
    static bool pwm_info_checked = false;
    if(!pwm_info_checked || MOTOR1_DUTY_MAX <= 0 || MOTOR2_DUTY_MAX <= 0)
    {
        motor_pwm_1.get_dev_info(&motor_1_pwm_info);//刷新左电机 PWM 通道信息
        motor_pwm_2.get_dev_info(&motor_2_pwm_info);//刷新右电机 PWM 通道信息
        pwm_info_checked = true;
    }

    incremental_pid.Speed_Measure();
    
    if(g_red_trigger_pid_brake_active)
    {
        speed_act = 0.0f;                  // 红块刹停调试期间持续锁目标速度为 0，防止图像线程下一帧把速度重新抬起来
        g_yaw_rate_target_snapshot = 0.0f; // 刹停期间目标角速度同步清零，只让左右轮按速度环压到 0，不再叠加转向差速
        g_yaw_rate_target_raw_snapshot = 0.0f; // 平滑前目标同步清零，方便示波器确认刹停已断开方向外环
        fuya_dutyL1 = 500;                 // 红块刹停时负压/电调回停车值，避免车停后负压继续工作
        fuya_dutyR1 = 500;                 // 右侧停车值同步维护，保持状态变量一致
    }

    float motor_speed_cmd = g_red_trigger_pid_brake_active ? 0.0f :
                            (g_assistant_speed_loop_tune_enable ? g_assistant_speed_loop_target : speed_act); // 速度环单调时直接使用 ch8 手动速度，其余情况沿用图像速度决策
    static int soft_start_speed_cmd = 0; // 缓启动当前输出速度指令（单位：编码器计数/控制周期）：仅在停车后重新起步的小段速度里逐拍抬升
    static uint8_t soft_start_active = 1; // 缓启动激活标志：停车时重新置 1，表示下一次从 0 起步要先进缓启动再回正常速度链
    static int soft_start_step_tick_accum = 0; // 缓启动加拍节拍累计器（单位：2ms 中断次数）：只在累计到设定节拍后才真正把 soft_start_speed_cmd 加一拍
    
    if(g_assistant_speed_loop_tune_enable)
    {
        soft_start_speed_cmd = (int)motor_speed_cmd; // 速度环单调需要观察目标速度阶跃响应，旁路缓启动，避免缓启动掩盖速度环参数效果
        soft_start_active = 0; // 单调期间关闭缓启动状态机：退出单调后由正常停车/起步逻辑重新接管
        soft_start_step_tick_accum = 0; // 清空缓启动节拍累计：防止退出单调时继承中间节拍
    }
    else if(motor_speed_cmd <= 0.0f)
    {
        soft_start_speed_cmd = 0; // 当前基础速度回到 0 时同步清空缓启动输出：保证下一次起步仍从 0 重新柔和抬升
        soft_start_active = 1; // 只要完整停车过，下一次重新给速度就再次进入“仅起步阶段生效”的缓启动
        soft_start_step_tick_accum = 0; // 完整停车时清空缓启动节拍累计：避免下一次起步继承上一轮残留半拍
    }
    else if(soft_start_active)
    {
        const int base_speed_cmd = (int)(motor_speed_cmd + 0.5f); // 当前基础速度整数值：缓启动只对这次停车后的起步过程做限速，不改原速度决策结果
        int soft_start_release_speed = base_speed_cmd; // 本次缓启动的释放阈值：默认不超过当前基础速度，避免低速档时被额外抬高
        if(soft_start_release_speed > SOFT_START_RELEASE_SPEED)
        {
            soft_start_release_speed = SOFT_START_RELEASE_SPEED; // 高速巡航档只在起步初段缓升到设定阈值，后面立即恢复原速度链响应
        }

        const int soft_start_step_interval = (SOFT_START_STEP_INTERVAL_2MS > 0) ? SOFT_START_STEP_INTERVAL_2MS : 1; // 缓启动节拍至少为 1：异常配置时退化回每个 2ms 都能加拍
        soft_start_step_tick_accum++; // 每进一次 2ms 内环先累计一拍：达到设定节拍后再真正增加速度
        if(soft_start_step_tick_accum >= soft_start_step_interval)
        {
            soft_start_step_tick_accum = 0; // 达到节拍后清零重新累计：保持固定“每 N 个 2ms 才 +1”的软启动节奏
            soft_start_speed_cmd += SOFT_START_STEP_PER_2MS; // 真正的缓启动加拍：仍沿用原有单次加拍幅度，只降低加拍频率
        }
        if(soft_start_speed_cmd > soft_start_release_speed)
        {
            soft_start_speed_cmd = soft_start_release_speed; // 缓启动输出上夹到起步释放阈值：只柔化最容易翘头的前半段
        }

        motor_speed_cmd = (float)soft_start_speed_cmd; // 起步阶段实际送入速度环的目标速度改为缓升值：其余主流程变量保持原样
        if(soft_start_speed_cmd >= soft_start_release_speed)
        {
            soft_start_active = 0; // 一旦跨过起步段就退出缓启动：后续正常加减速完全回到原控制链，不继续拖慢响应
            soft_start_step_tick_accum = 0; // 缓启动释放后清掉节拍累计：防止下一次重新停车起步时从中间节拍接着算
        }
    }
    incremental_pid.madasudu(motor_speed_cmd);
    // 左电机原始有符号 PWM（速度环直接算出的控制量，未叠加起转底座）
    int pwm_left_signed_raw = incremental_pid.pwml;
    // 右电机原始有符号 PWM（速度环直接算出的控制量，未叠加起转底座）
    int pwm_right_signed_raw = incremental_pid.pwmr;
    // 左电机叠加固定死区 PWM：简化后常态有效，便于你主调 P、只把基底当作跨死区补偿
    int pwm_left_signed = apply_motor_start_bias_signed(pwm_left_signed_raw, incremental_pid.Speed_Goal_l);
    // 右电机叠加固定死区 PWM：简化后常态有效，便于你主调 P、只把基底当作跨死区补偿
    int pwm_right_signed = apply_motor_start_bias_signed(pwm_right_signed_raw, incremental_pid.Speed_Goal_r);
    // 左电机最终输出占空比（发给 PWM，必须非负）
    int pwm_left_out = 0;
    // 右电机最终输出占空比（发给 PWM，必须非负）
    int pwm_right_out = 0;

    // 双方向驱动：根据控制量符号切换方向脚
    if(pwm_left_signed >= 0)
    {
        motor_dir_1.set_level(MOTOR_DIR_FORWARD_LEVEL);//左电机正转方向电平
        pwm_left_out = pwm_left_signed;
    }
    else
    {
        //motor_dir_1.set_level(MOTOR_DIR_FORWARD_LEVEL);
        motor_dir_1.set_level(MOTOR_DIR_REVERSE_LEVEL);//左电机反转方向电平
        pwm_left_out = -pwm_left_signed;//PWM 设备接口只收无符号占空比，反转时改为发送绝对值，方向由 DIR 脚承担
    }

    if(pwm_right_signed >= 0)
    {
        motor_dir_2.set_level(MOTOR_DIR_FORWARD_LEVER);//右电机正转方向电平
        pwm_right_out = pwm_right_signed;
    }
    else
    {
        //motor_dir_2.set_level(MOTOR_DIR_FORWARD_LEVER);
        motor_dir_2.set_level(MOTOR_DIR_REVERSE_LEVER);//右电机反转方向电平
        pwm_right_out = -pwm_right_signed;//PWM 设备接口只收无符号占空比，反转时改为发送绝对值，方向由 DIR 脚承担
    }
    const int pwm_left_limit = (MOTOR1_DUTY_MAX > 0) ? MOTOR1_DUTY_MAX : speed_base; // 左电机最终占空比上限：优先用硬件 duty_max，异常时回退 speed_base
    const int pwm_right_limit = (MOTOR2_DUTY_MAX > 0) ? MOTOR2_DUTY_MAX : speed_base; // 右电机最终占空比上限：前馈叠加后仍要保证不会超过 PWM 设备允许范围
    if((pwm_left_limit > 0) && (pwm_left_out > pwm_left_limit))
    {
        pwm_left_out = pwm_left_limit; // 前馈和 PID 叠加后的最终左占空比限幅，避免高速目标时 duty 越界
    }
    if((pwm_right_limit > 0) && (pwm_right_out > pwm_right_limit))
    {
        pwm_right_out = pwm_right_limit; // 前馈和 PID 叠加后的最终右占空比限幅，避免高速目标时 duty 越界
    }
    
    //motor_pwm_1.set_duty(4000);//左电机占空比
    //motor_pwm_2.set_duty(4000);//右电机占空比
    motor_pwm_1.set_duty(pwm_left_out);//左电机占空比：起转底座已在有符号 PWM 域处理，这里直接下发绝对值
    motor_pwm_2.set_duty(pwm_right_out);//右电机占空比：起转底座已在有符号 PWM 域处理，这里直接下发绝对值
    //printf("dianji");

#if MOTOR_DEBUG_PRINT
    // 低频打印关键变量，便于调试左右占空比与编码器反馈
    static int motor_dbg_tick = 0;
    if((++motor_dbg_tick % 200) == 0)
    {
        // 左占空比分母：优先用硬件 duty_max，异常时回退 speed_base
        const int duty_l_den = (MOTOR1_DUTY_MAX > 0) ? MOTOR1_DUTY_MAX : speed_base;
        // 右占空比分母：优先用硬件 duty_max，异常时回退 speed_base
        const int duty_r_den = (MOTOR2_DUTY_MAX > 0) ? MOTOR2_DUTY_MAX : speed_base;
        // 左占空比百分比（异常分母时为回退估算值）
        const float duty_l_pct = (duty_l_den > 0) ? (100.0f * (float)pwm_left_out / (float)duty_l_den) : 0.0f;
        // 右占空比百分比（异常分母时为回退估算值）
        const float duty_r_pct = (duty_r_den > 0) ? (100.0f * (float)pwm_right_out / (float)duty_r_den) : 0.0f;
        // 分母来源标签：HW=硬件上限，FB=回退 speed_base
        const char* duty_src_l = (MOTOR1_DUTY_MAX > 0) ? "HW" : "FB";
        // 分母来源标签：HW=硬件上限，FB=回退 speed_base
        const char* duty_src_r = (MOTOR2_DUTY_MAX > 0) ? "HW" : "FB";
        // 左方向脚电平（1=正转方向，0=反转方向）
        const int dir_l_level = (pwm_left_signed >= 0) ? MOTOR_DIR_FORWARD_LEVEL : MOTOR_DIR_REVERSE_LEVEL;
        // 右方向脚电平（1=正转方向，0=反转方向）
        const int dir_r_level = (pwm_right_signed >= 0) ? MOTOR_DIR_FORWARD_LEVER : MOTOR_DIR_REVERSE_LEVER;
         printf("[motor] spd_cmd=%.1f goalL=%.1f goalR=%.1f encL=%d encR=%d rawL=%d drvL=%d dirL=%d outL=%d(%.3f%%/%d,%s) rawR=%d drvR=%d dirR=%d outR=%d(%.3f%%/%d,%s) chujie=%d start=%d\n",
                speed_act,
                incremental_pid.Speed_Goal_l,
                incremental_pid.Speed_Goal_r,
                incremental_pid.encoder_left,
                incremental_pid.encoder_right,
                pwm_left_signed_raw,
                pwm_left_signed,
                dir_l_level,
                pwm_left_out,
                duty_l_pct,
                duty_l_den,
                duty_src_l,
                pwm_right_signed_raw,
                pwm_right_signed,
                dir_r_level,
                pwm_right_out,
               duty_r_pct,
                duty_r_den,
                duty_src_r,
                chujie,
                tuxiang_start);
    }
#endif

}
/*****************************************纯跟踪*************************************/
int duty = 0;
float error_last = 0;
float error;
volatile float g_error_snapshot = 0.0f; // 控制误差快照：仅在图像线程完成一整帧循迹计算后更新，供 5ms 电机回调稳定读取

// 圆环状态机可调参数区：
// 只收口本轮确实需要结合赛道调的状态切换阈值，方便赛道边直接找和改。
// 调参顺序建议先改里程门槛，再改反方向边线点数门槛；若出环仍偏早，优先增大里程阈值；若已到位但迟迟不出环，再适当降低边线点数阈值。
int yuanhuan2 =8000;
int g_round_state3_entry_distance_min = 10000; // 圆环状态2进入状态3的最小累计里程（单位：编码器绝对步数和）：越大越不容易过早出环，但过大可能晚出环
int g_round_state3_opposite_edge_pts_min = 20; // 圆环状态2进入状态3的反方向边线最小点数（单位：重采样边线点数）：越大越要求出环侧边线恢复充分，但过大可能卡在状态2

// 统一获取“当前控制实际使用的预瞄点”：
// - apply_bias=false 时返回原始中线上的预瞄点
// - apply_bias=true  时返回叠加任务偏置后的控制预瞄点
static bool is_podao_no_perspective_active();
static bool is_podao_state_active(); // 坡道状态判断：只表示坡道状态机正在运行，不代表关闭逆透视

static bool is_curve_pid_preview_allowed_for_frame()
{
    return g_segmented_direction_pid_enable &&
           yuanhuan == 0 && luzhang == 0 && shizi == 0 &&
           g_task_mode == TASK_MODE_NONE && !is_podao_state_active() &&
           g_preview_source_mode == PREVIEW_SOURCE_MID; // 只让普通巡线中线预瞄切弯道档，元素/单边线仍用各自预瞄策略
}

static int get_active_preview_index()
{
    const uint8_t curve_preview_active =
        (is_curve_pid_preview_allowed_for_frame() && g_curve_diff_active_snapshot) ? 1 : 0;
    return curve_pid_select_preview_index(yumao, yumao_curve, curve_preview_active); // 弯道 PID 滞回打开时使用单独预瞄点
}

static bool get_tracking_preview_point_xy_by_index(int preview_idx, int* preview_x, int* preview_y, bool apply_bias)
{
    if(preview_x == nullptr || preview_y == nullptr)
    {
        return false;
    }

    float src_x = 0.0f; // 原始预瞄点 x 坐标（像素）：来自当前控制侧的逆透视中线
    float src_y = 0.0f; // 原始预瞄点 y 坐标（像素）：与 src_x 对应的中线纵坐标
    if(g_preview_source_mode == PREVIEW_SOURCE_LEFT_EDGE && Lnum2 > 0)
    {
        const int idx = clip(preview_idx, 0, Lnum2 - 1); // 左边线预瞄索引：沿当前控制实际使用的左边线，在指定预瞄层取点
        src_x = L_out[idx][0];
        src_y = L_out[idx][1];
    }
    else if(g_preview_source_mode == PREVIEW_SOURCE_RIGHT_EDGE && Rnum2 > 0)
    {
        const int idx = clip(preview_idx, 0, Rnum2 - 1); // 右边线预瞄索引：沿当前控制实际使用的右边线，在指定预瞄层取点
        src_x = R_out[idx][0];
        src_y = R_out[idx][1];
    }
    else if(xunxian_dir == -1 && Lmidnum2 > 0)
    {
        const int idx = clip(preview_idx, 0, Lmidnum2 - 1); // 左侧控制时对应的预瞄点索引：按指定预瞄层在当前控制中线取点
        src_x = Lout_MID[idx][0];
        src_y = Lout_MID[idx][1];
    }
    else if(xunxian_dir == 1 && Rmidnum2 > 0)
    {
        const int idx = clip(preview_idx, 0, Rmidnum2 - 1); // 右侧控制时对应的预瞄点索引：按指定预瞄层在当前控制中线取点
        src_x = Rout_MID[idx][0];
        src_y = Rout_MID[idx][1];
    }
    else
    {
        return false;
    }

    const int bias_x = apply_bias ? g_preview_bias_x : 0;         // 任务逻辑附加的横向偏置（像素）：左绕/右绕时只平移控制目标点
    *preview_x = clip((int)(src_x + bias_x + 0.5f), 0, LCDW - 1); // 控制实际使用的预瞄点 x 坐标（像素）
    *preview_y = clip((int)(src_y + 0.5f), 0, LCDH - 1);          // 控制实际使用的预瞄点 y 坐标（像素）
    return true;
}

static bool get_active_preview_point_xy(int* preview_x, int* preview_y, bool apply_bias)
{
    return get_tracking_preview_point_xy_by_index(get_active_preview_index(), preview_x, preview_y, apply_bias); // 当前方向误差主链预瞄点：普通状态使用 yumao
}

static float clamp_curve_pid_unit(float value)
{
    if(value < 0.0f)
    {
        return 0.0f; // 分段 PID 混合下限：0 表示完全使用当前普通巡线 P/D
    }
    if(value > 1.0f)
    {
        return 1.0f; // 分段 PID 混合上限：1 表示完全使用当前弯道 P/D
    }
    return value;
}

static void update_segmented_direction_pid_blend()
{
    static uint8_t blend_valid = 0; // 分段 PID 低通状态有效标志：退出普通巡线后清零，避免元素后残留弯道档
    static float blend_filtered = 0.0f; // 分段 PID 低通状态（单位：0~1）：0=普通巡线档，1=弯道档

    const bool force_curve_for_bypass = false; // 路障/识别绕行都使用普通 PID，不再强制切弯道 PID
    if(force_curve_for_bypass)
    {
        blend_valid = 1;
        blend_filtered = 1.0f;
        g_curve_pid_blend_snapshot = 1.0f;
        g_curve_diff_active_snapshot = 1;
        return;
    }

    const bool allowed = g_segmented_direction_pid_enable &&
                         yuanhuan == 0 && luzhang == 0 && shizi == 0 &&
                         g_task_mode == TASK_MODE_NONE && !is_podao_state_active() &&
                         g_preview_source_mode == PREVIEW_SOURCE_MID; // 只在普通巡线中线预瞄生效，元素/单边线控制保持原参数
    if(!allowed)
    {
        blend_valid = 0;
        blend_filtered = 0.0f;
        g_curve_pid_blend_snapshot = 0.0f;
        g_curve_diff_active_snapshot = 0;
        return;
    }

    const int preview_idx = get_active_preview_index(); // 当前方向外环实际预瞄层，单位：重采样点索引
    const int far_offset = (g_curve_ff_speed_far_offset > 0) ? g_curve_ff_speed_far_offset : 1; // 复用速度曲率远点偏移，至少向前 1 点
    const int point_count = (xunxian_dir == -1) ? Lmidnum2 : ((xunxian_dir == 1) ? Rmidnum2 : 0); // 当前控制中线真实点数，防止远点被 clip 到线尾
    float curve_score_px = std::fabs((float)g_error_snapshot) * ((g_curve_pid_error_weight > 0.0f) ? g_curve_pid_error_weight : 0.0f); // 误差兜底分，单位：等效像素
    float preview_curve_px = 0.0f; // 近远预瞄横向差原始值（单位：像素）：用于打印判断弯道的主依据
    uint8_t preview_curve_valid = 0; // 近远预瞄差是否有效：0 表示线长不够或取点失败，只能看误差兜底

    if(preview_idx >= 0 && point_count > preview_idx + far_offset)
    {
        int preview_x_now = 0;
        int preview_y_now = 0;
        int preview_x_far = 0;
        int preview_y_far = 0;
        if(get_tracking_preview_point_xy_by_index(preview_idx, &preview_x_now, &preview_y_now, true) &&
           get_tracking_preview_point_xy_by_index(preview_idx + far_offset, &preview_x_far, &preview_y_far, true))
        {
            preview_curve_px = std::fabs((float)preview_x_far - (float)preview_x_now); // 近远预瞄横向差，单位：像素
            preview_curve_valid = 1;
            if(preview_curve_px > curve_score_px)
            {
                curve_score_px = preview_curve_px;
            }
        }
    }

    float straight_score_px = g_curve_pid_straight_score_px;
    float full_curve_score_px = g_curve_pid_full_curve_score_px;
    if(straight_score_px < 0.0f)
    {
        straight_score_px = 0.0f; // 阈值异常保护：直道阈值不能为负
    }
    if(full_curve_score_px <= straight_score_px)
    {
        full_curve_score_px = straight_score_px + 1.0f; // 满弯阈值必须大于直道阈值，避免除零或反向区间
    }

    const float blend_raw = clamp_curve_pid_unit((curve_score_px - straight_score_px) / (full_curve_score_px - straight_score_px));
    const float alpha = clamp_curve_pid_unit(g_curve_pid_blend_alpha);
    if(!blend_valid)
    {
        blend_filtered = blend_raw; // 首次进入普通巡线直接贴合当前判断，避免入弯参数慢半拍
        blend_valid = 1;
    }
    else
    {
        blend_filtered = blend_filtered * (1.0f - alpha) + blend_raw * alpha;
    }
    g_curve_pid_blend_snapshot = clamp_curve_pid_unit(blend_filtered);
    g_curve_diff_active_snapshot = curve_pid_next_diff_active(curve_score_px,
                                                              full_curve_score_px,
                                                              g_curve_pid_diff_hysteresis_px,
                                                              g_curve_diff_active_snapshot); // 差速弯道档走滞回状态，避免满弯阈值附近反复开关

    static int curve_pid_dbg_tick = 0; // 分段 PID 打印节流计数器：避免每帧刷屏影响主循环实时性
    const int dbg_interval = (g_curve_pid_debug_print_interval > 0) ? g_curve_pid_debug_print_interval : 1;
    if(g_curve_pid_debug_print_enable && (++curve_pid_dbg_tick % dbg_interval) == 0)
    {
        printf("[分段PID] 曲率分=%.1f 近远差=%.1f 远点有效=%d 误差=%.1f 直道阈值=%.1f 满弯阈值=%.1f 原始混合=%.2f 当前混合=%.2f 弯道差速=%d 点数=%d 预瞄=%d 远点偏移=%d 控制侧=%d\r\n",
               curve_score_px,
               preview_curve_px,
               (int)preview_curve_valid,
               (float)g_error_snapshot,
               straight_score_px,
               full_curve_score_px,
               blend_raw,
               (float)g_curve_pid_blend_snapshot,
               (int)g_curve_diff_active_snapshot,
               point_count,
               preview_idx,
               far_offset,
               xunxian_dir);
    }
}

static float apply_round_min_error(float lateral_error_px); // 圆环2误差修正：超过后半段里程后直接按圆环方向给最小误差下限
static bool is_round_state2_min_error_ready(); // 圆环2最小误差里程窗口判断：圆环2且超过状态3进入最小里程后生效
static float apply_podao_error_limit(float raw_error_px); // 坡道误差限幅：只在坡道状态下限制方向外环输入误差
static void print_round2_error_debug(float final_error_px, const char* source_tag); // 圆环2误差调试打印：输出圆环方向、控制侧、里程和最终误差

void PIDController::get_error(void)
{
    if(g_preview_source_mode == PREVIEW_SOURCE_MID &&
       ((xunxian_dir == -1 && Lmidnum2 <= 0) || (xunxian_dir == 1 && Rmidnum2 <= 0)))
    {
        if(is_round_state2_min_error_ready())
        {
            error = apply_podao_error_limit(apply_round_min_error(0.0f)); // 坡道状态下最终误差限幅到 ±g_podao_error_limit_px
            error_last = error;
            g_error_snapshot = error;
            duty = 0;
            print_round2_error_debug(error, "里程兜底");
            return;
        }
        error = 0.0f;              // 无有效中线且没有圆环里程兜底时，方向误差回到 0
        error_last = error;        // 同步本帧最终误差，避免 D 项拿到旧方向
        g_error_snapshot = error;  // 控制线程读取的误差快照同步更新
        duty = 0;                  // 无有效中线时不输出额外转向差速
        return;
    }

    int preview_x = 0; // 当前控制实际使用的预瞄点 x 坐标（像素）
    int preview_y = 0; // 当前控制实际使用的预瞄点 y 坐标（像素）
    if(!get_active_preview_point_xy(&preview_x, &preview_y, true))
    {
        if(is_round_state2_min_error_ready())
        {
            error = apply_podao_error_limit(apply_round_min_error(0.0f)); // 坡道状态下最终误差限幅到 ±g_podao_error_limit_px
            error_last = error;
            g_error_snapshot = error;
            duty = 0;
            print_round2_error_debug(error, "里程兜底");
            return;
        }
        error = 0.0f;              // 预瞄点取不到且没有圆环里程兜底时，方向误差回到 0
        error_last = error;        // 同步本帧最终误差，防止恢复取点时 D 项方向跳变
        g_error_snapshot = error;  // 控制线程误差快照同步更新
        duty = 0;
        return;
    }
    const float lateral_error_px = (float)preview_x - (LCDW / 2.0f); // 车身横向偏差距离（单位：像素）：向右为正，直接作为方向环误差输入
    error = apply_podao_error_limit(apply_round_min_error(lateral_error_px)); // 圆环2先套最小误差，坡道状态最后限幅
    error_last = error;                                               // 记录本帧误差：保留给后续图像侧判据或调试复用
    g_error_snapshot = error;                                         // 仅在整帧图像处理完成后更新一次快照，保证控制线程读取稳定
    print_round2_error_debug(error, "正常取点");
    
}

//摄像头
bool initCamera()
{
    g_lq_camera = std::make_unique<lq_camera_ex>(CAMERA_FRAME_W, CAMERA_FRAME_H, 90, LQ_CAMERA_0CPU_MJPG, LQ_CAMERA_PATH);
    if(!g_lq_camera || !g_lq_camera->is_cam_opened())
    {
        g_lq_camera.reset();
        return false;
    }
    if(!g_lq_camera->set_exposure_manual(100)) // 灵眼 Pro 手动曝光值：官方建议 20~200，现场调曝光直接改这里
    {
        g_lq_camera->stop_collect();
        g_lq_camera.reset();
        return false;
    }

    frame = cv::Mat(CAMERA_FRAME_H, CAMERA_FRAME_W, CV_8UC3);
    frame2 = cv::Mat(LCDH, LCDW, CV_8UC3);
    gray_frame_full = cv::Mat(CAMERA_FRAME_H, CAMERA_FRAME_W, CV_8UC1);
    gray_frame = cv::Mat(LCDH, LCDW, CV_8UC1);
    compressed = cv::Mat(LCDH, LCDW, CV_8UC1);

    return true;
}


void image_process()
{
    if(!g_lq_camera || !g_lq_camera->get_frame_raw_gray(frame, gray_frame_full) || frame.empty() || gray_frame_full.empty()) {
        // printf("Error: Could not capture frame\n");
        return;
    }

    cv::resize(frame, frame2, cv::Size(LCDW, LCDH), 0, 0, cv::INTER_AREA);      // 原始 320x240 彩图缩到 160x120，后续巡线和红块减速都用该坐标系
    cv::resize(gray_frame_full, gray_frame, cv::Size(LCDW, LCDH), 0, 0, cv::INTER_AREA); // 灰度同样缩到 160x120 再二值化，保持 Pixle 和历史巡线坐标一致
#if FAST_PREPROCESS
    // 轻量去噪当前先注释：你要求先把 3x3 降噪关掉，方便确认真正拖慢的是预处理还是别的链路
    // cv::blur(gray_frame, gray_frame, cv::Size(3, 3));
#endif

    cv::threshold(gray_frame, compressed, 0, 255, cv::THRESH_OTSU);

    int white_count = 0;
    for(uint8_t i=0; i<120; i++)
    {
        uint8_t *ptr = compressed.ptr(i);
        for(uint8_t j=0; j<160; j++)
        {
            uint8_t bin = (ptr[j] > 127) ? 1 : 0;
            Pixle[i][j] = bin;
            white_count += bin;
        }
    }
#if FAST_PREPROCESS
    // OTSU 极端失败时用均值阈值兜底，避免全黑/全白
    const float white_ratio = (float)white_count / (LCDH * LCDW);
    if(white_ratio < 0.02f || white_ratio > 0.98f)
    {
        const uint8_t mean_thr = (uint8_t)cv::mean(gray_frame)[0];                                     // 全图均值阈值：仅在自动大津法结果极端失真时兜底，避免整张图直接全黑或全白
        cv::threshold(gray_frame, compressed, mean_thr, 255, cv::THRESH_BINARY);
        for(uint8_t i=0; i<120; i++)
        {
            uint8_t *ptr = compressed.ptr(i);
            for(uint8_t j=0; j<160; j++)
            {
                Pixle[i][j] = (ptr[j] > 127) ? 1 : 0;
            }
        }
    }
#endif

    // 左右包黑边：
    // - 这里必须放在所有二值化/兜底重写 Pixle 之后，确保极端情况下图像边缘稳定被当作黑边界；
    // - 只作用于循迹算法使用的 Pixle，不改摄像头原图和分类输入。
    for(uint8_t i = 0; i < LCDH; i++)
    {
        Pixle[i][0] = 0;          // 最左侧第 1 列强制置黑：让八邻域在贴边时可直接把边缘当边线
        Pixle[i][1] = 0;          // 最左侧第 2 列强制置黑：增加边缘判定厚度，避免单列噪声失效
        Pixle[i][LCDW - 2] = 0;   // 最右侧倒数第 2 列强制置黑：对称处理右边缘
        Pixle[i][LCDW - 1] = 0;   // 最右侧第 1 列强制置黑：让右边缘在极端丢线时也能作为边界参与搜线
    }

    // 注意：图传发送时机放在 ImageProcess() 末尾，确保边线计算完成后再发
}

int higl = 40;
int higr = 40;
uint8_t lwline=0;//最长白列的x坐标
uint8_t lw=120;//长度，y坐标
int Dir[8][2] = { {0,-1},{1,-1},{1,0},{1,1},{0,1},{-1,1},{-1,0},{-1,-1} };
float L_line[100][2];
float R_line[100][2];
float L_line_raw_for_red[100][2]; // 红块连边线判断用左原始边线缓存（单位：像素坐标）：保存 touxian() 前坐标，不参与主巡线控制
float R_line_raw_for_red[100][2]; // 红块连边线判断用右原始边线缓存（单位：像素坐标）：保存 touxian() 前坐标，不参与主巡线控制
float L_out[100][2];
float R_out[100][2];
float Mid_line[100][2];
int Rnum2;
int Lnum2;
int L_amount = 100, R_amount = 100;  //左右边界搜点时最多允许的点
int Lnum, Rnum;
int Lnum_raw_for_red = 0; // 红块连边线判断用左原始边线点数（单位：点）：与 L_line_raw_for_red 同步更新
int Rnum_raw_for_red = 0; // 红块连边线判断用右原始边线点数（单位：点）：与 R_line_raw_for_red 同步更新
float rood_wid = 40;//赛道宽度（逆透视后初值，后续由动态宽度低通更新）

static int get_common_seed_hig()
{
    const int common_hig = (higl < higr) ? higl : higr; // 公共起始搜索高度：取左右当前搜索行中更靠近图像底部的一侧，供最长白列等公共逻辑复用
    return clip(common_hig, 1, LCDH - 2);
}

static void cache_raw_track_edges_for_red()
{
    Lnum_raw_for_red = clip(Lnum, 0, 100); // 左原始边线有效点数（单位：点）：限制到缓存容量，防止异常点数越界
    Rnum_raw_for_red = clip(Rnum, 0, 100); // 右原始边线有效点数（单位：点）：限制到缓存容量，防止异常点数越界
    for(int i = 0; i < Lnum_raw_for_red; i++)
    {
        L_line_raw_for_red[i][0] = L_line[i][0]; // 左原始边线 x（单位：像素列）：保持二值图原坐标，用于红块贴边排除
        L_line_raw_for_red[i][1] = L_line[i][1]; // 左原始边线 y（单位：像素行）：保持二值图原坐标，用于红块贴边排除
    }
    for(int i = 0; i < Rnum_raw_for_red; i++)
    {
        R_line_raw_for_red[i][0] = R_line[i][0]; // 右原始边线 x（单位：像素列）：保持二值图原坐标，用于红块贴边排除
        R_line_raw_for_red[i][1] = R_line[i][1]; // 右原始边线 y（单位：像素行）：保持二值图原坐标，用于红块贴边排除
    }
}

static uint8_t classification_with_bottom_limit(int x, int y, int k, int bottom_limit_y)
{
    const int i = x + Dir[k][0];                          // 邻域点 x 坐标：按八邻域方向表偏移得到
    const int j = y + Dir[k][1];                          // 邻域点 y 坐标：按八邻域方向表偏移得到
    if(j > bottom_limit_y)
    {
        return 1;                                         // 超过当前侧允许的最低搜索行后视为黑点，防止八邻域往图像底部继续下探
    }
    if(j <= 1 || i <= 3 || i >= LCDW - 3)
    {
        return 2;                                         // 超出图像有效范围时返回 2，维持你原有“非法点/边界点”语义
    }
    return (Pixle[j][i] == 1) ? 0 : 1;                   // 白点返回 0，黑点返回 1，保持原先模板判定约定
}
extern int podao;
static int get_encoder_step_abs_sum(); // 最长白列减速提前使用该里程 helper，函数体在元素状态机工具区
volatile uint8 white_jiansu_flag ;
int jiansu_juli;
uint8 jiansu_lengque_flag;
int lengque_juli;
// 贪心算法求最长白列
void find_longest_white_column()
{ 
    const int common_hig = get_common_seed_hig(); // 当前公共搜索高度：用于最长白列兜底中心的扫描行，避免继续引用已删除的旧 hig 变量
    lw = LCDH;
    lwline = 0;
    for(uint8 i=50; i<110; i+=3)
    {
        if(Pixle[DISPLAY_HEIGHT-common_hig][i])
        {
            for(int j=DISPLAY_HEIGHT-common_hig; j>=2; j--)
            {
                //贪心算法求最长白列
                if((Pixle[j][i]==1 && Pixle[j-1][i]==0 && Pixle[j-2][i]==0))
                {
                    if(j<lw)
                    {
                        lw=j;
                        lwline=i;
                    }
                    break;
                }
            }
        }
    }
    //printf("%d\n",lw);
    if(lw > white_jiansu_yuzhi && jiansu_lengque_flag == 0 && white_jiansu_flag == 0 && yuanhuan == 0 && luzhang == 0 && shizi == 0 && podao == 0)
    {
        white_jiansu_flag = 1;
    }
}

void longest_white_column_jiansu()
{
if(white_jiansu_flag == 1)
{
   jiansu_juli += get_encoder_step_abs_sum();

if(jiansu_juli > jiansu_licheng)
{
    white_jiansu_flag = 0;
    jiansu_juli = 0;
    jiansu_lengque_flag = 1;
}
}
if(jiansu_lengque_flag==1)
{
    lengque_juli += get_encoder_step_abs_sum();
    if(lengque_juli > jiansu_lengque)
    {
        jiansu_lengque_flag = 0;
        lengque_juli = 0;
    }
}
}

uint8_t classification(int x,int y,int k)
{
        const int bottom_limit_y = LCDH - get_common_seed_hig(); // 默认公共下边界：兼容仍调用旧接口的代码路径，避免未迁移位置再次编译失败
        return classification_with_bottom_limit(x, y, k, bottom_limit_y);
}

uint16 L_C,R_C;

static bool find_left_seed_with_retry(float *seed_x, float *seed_y, int *seed_hig, int max_seed_hig)
{
    int current_hig = clip(*seed_hig, 1, LCDH - 2);         // 左边线当前实际搜索高度：以你传入的 len 为起点，失败时再单侧上移 10 行
    const int hig_limit = clip(max_seed_hig, 1, LCDH - 2);  // 左边线允许抬高的最大高度：防止无上限上移导致扫到太高位置
     //printf("%d",lwline);
    while(current_hig <= hig_limit)
    {
        const int seed_y_now = LCDH - current_hig - 1;      // 当前左边线起始搜索行 y：越大越靠近图像底部
        const int bottom_limit_y = LCDH - current_hig;      // 当前左边线允许的最低邻域行：保持旧 hig 版本的搜索边界语义
        if(Pixle[seed_y_now][100] != 0)
        {
            for(int16 i = 100; i > 0; i--)
            {
                const uint8_t cls_now = classification_with_bottom_limit(i, seed_y_now, 6, bottom_limit_y); // 当前候选点的左侧模板分类结果：1=黑白跳变候选，2=越界
                if(cls_now == 2)
               {
                    break;                                   // 当前搜索行已经扫到边界仍没命中，转去更高 10 行继续找，保持你的鲁棒性思路
                }
                if(cls_now == 1 &&
                   classification_with_bottom_limit(i + 1, seed_y_now, 6, bottom_limit_y) == 1 &&
                   classification_with_bottom_limit(i + 2, seed_y_now, 6, bottom_limit_y) == 0)
                {
                    const float candidate_x = (float)(i + 2); // 左边线候选起始点 x：保持你原先“命中后回写 i+2”的规则
                    *seed_x = candidate_x;                  // 左边线起始点 x：保持你原先“命中后回写 i+2”的规则
                    *seed_y = (float)seed_y_now;            // 左边线起始点 y：记录本次实际命中的搜索行，供后续八邻域单侧爬线使用
                    *seed_hig = current_hig;                // 左边线最终搜索高度：给最长白列/调试逻辑保留本帧真实搜索位置
                    return true;
                }
            }
        }

        if(current_hig + 10 > hig_limit)
        {
            break;                                          // 再上移就超出你设定的上限时直接结束，避免多做无效搜索
        }
        current_hig += 10;                                  // 左边线当前行没找到种子：按你的想法只抬高左侧 10 行继续重找
    }

    *seed_hig = current_hig;                                // 左边线没找到时也把最后尝试的高度写回，便于后续公共调试逻辑保持一致
    return false;
}

static bool find_right_seed_with_retry(float *seed_x, float *seed_y, int *seed_hig, int max_seed_hig)
{
    int current_hig = clip(*seed_hig, 1, LCDH - 2);         // 右边线当前实际搜索高度：和左侧独立维护，避免一侧失败拖另一侧
    const int hig_limit = clip(max_seed_hig, 1, LCDH - 2);  // 右边线允许抬高的最大高度：与左侧一致，方便保持成对调试

    while(current_hig <= hig_limit)
    {
        const int seed_y_now = LCDH - current_hig - 1;      // 当前右边线起始搜索行 y：越大越靠近图像底部
        const int bottom_limit_y = LCDH - current_hig;      // 当前右边线允许的最低邻域行：保持旧 hig 版本的搜索边界语义
        if(Pixle[seed_y_now][60] != 0)
        {
            for(int16 i = 60; i < LCDW; i++)
            {
                const uint8_t cls_now = classification_with_bottom_limit(i, seed_y_now, 2, bottom_limit_y); // 当前候选点的右侧模板分类结果：1=黑白跳变候选，2=越界
                if(classification_with_bottom_limit(i - 1, seed_y_now, 2, bottom_limit_y) == 2)
                {
                    break;                                   // 当前搜索行已经扫到边界仍没命中，转去更高 10 行继续找，保持你的鲁棒性思路
                }
                if(cls_now == 1 &&
                   classification_with_bottom_limit(i - 1, seed_y_now, 2, bottom_limit_y) == 1 &&
                   classification_with_bottom_limit(i - 2, seed_y_now, 2, bottom_limit_y) == 0)
                {
                    const float candidate_x = (float)(i - 2); // 右边线候选起始点 x：保持你原先“命中后回写 i-2”的规则
                    *seed_x = candidate_x;                  // 右边线起始点 x：保持你原先“命中后回写 i-2”的规则
                    *seed_y = (float)seed_y_now;            // 右边线起始点 y：记录本次实际命中的搜索行，供后续八邻域单侧爬线使用
                    *seed_hig = current_hig;                // 右边线最终搜索高度：给最长白列/调试逻辑保留本帧真实搜索位置
                    return true;
                }
            }
        }

        if(current_hig + 10 > hig_limit)
        {
            break;                                          // 再上移就超出你设定的上限时直接结束，避免多做无效搜索
        }
        current_hig += 10;                                  // 右边线当前行没找到种子：按你的想法只抬高右侧 10 行继续重找
    }

    *seed_hig = current_hig;                                // 右边线没找到时也把最后尝试的高度写回，便于后续公共调试逻辑保持一致
    return false;
}

static int trace_left_boundary_from_seed(float line[][2], const float seed_x, const float seed_y, bool *first_step_failed);   // 左边线单次爬线入口：给首步失败后的邻近重试辅助函数前向声明
static int trace_right_boundary_from_seed(float line[][2], const float seed_x, const float seed_y, bool *first_step_failed);  // 右边线单次爬线入口：给首步失败后的邻近重试辅助函数前向声明
static void update_red_roi_cache_and_preview();                                                                      // 红块 ROI 缓存与图传框选更新入口：在图像主线程里统一刷新，避免图传和推理取到不同帧
static int find_luzhang_red_connected_dir();                                                                         // 路障红色确认入口：检测红色白黑跳变点是否连接原始边线，返回 1=左边线，-1=右边线，0=未命中

static int retry_left_boundary_after_first_step_fail(float line[][2], const float seed_x, const float seed_y)
{
    const int retry_offsets[] = {-1, -2, 1, 2};        // 左边线首步失败后的重试顺序：按你的要求先向左找第 1/2 个点，再向右找第 1/2 个点
    for(unsigned int idx = 0; idx < sizeof(retry_offsets) / sizeof(retry_offsets[0]); idx++)
    {
        const float retry_seed_x = (float)clip((int)(seed_x + 0.5f) + retry_offsets[idx], 5, LCDW - 5); // 左边线重试 seed：只在原起始点附近做 1~2 像素横向微调，不改原起始点搜索判据
        bool retry_first_step_failed = false;                                                            // 当前这次邻近重试是否仍在首步失败：只有完全失败时才继续尝试下一个邻近点
        const int traced_count = trace_left_boundary_from_seed(line, retry_seed_x, seed_y, &retry_first_step_failed);
        if(!retry_first_step_failed || traced_count > 1)
        {
            return traced_count;
        }
    }

    return 1;
}

static int retry_right_boundary_after_first_step_fail(float line[][2], const float seed_x, const float seed_y)
{
    const int retry_offsets[] = {1, 2, -1, -2};        // 右边线首步失败后的重试顺序：按你的要求先向右找第 1/2 个点，再向左找第 1/2 个点
    for(unsigned int idx = 0; idx < sizeof(retry_offsets) / sizeof(retry_offsets[0]); idx++)
    {
        const float retry_seed_x = (float)clip((int)(seed_x + 0.5f) + retry_offsets[idx], 5, LCDW - 5); // 右边线重试 seed：只在原起始点附近做 1~2 像素横向微调，不改原起始点搜索判据
        bool retry_first_step_failed = false;                                                             // 当前这次邻近重试是否仍在首步失败：只有完全失败时才继续尝试下一个邻近点
        const int traced_count = trace_right_boundary_from_seed(line, retry_seed_x, seed_y, &retry_first_step_failed);
        if(!retry_first_step_failed || traced_count > 1)
        {
            return traced_count;
        }
    }

    return 1;
}

static int trace_left_boundary_from_seed(float line[][2], const float seed_x, const float seed_y, bool *first_step_failed)
{
    const int max_trace_points = 100;                  // 单条边线最大原始爬线点数：与 line[100][2] 数组容量保持一致，避免越界
    const int bottom_limit_y = (int)(seed_y + 1.5f);  // 左边线允许的最低搜索行：保持原逻辑“最多只比起始行低一行”的约束，避免往图像底部误爬
    int direction_now = 6;                             // 左边线当前前进方向：延续你原来左线顺时针搜索的初始方向定义
    int search_anchor_direction = 6;                   // 左边线邻域搜索基准方向：每成功走一步后同步更新，控制下一步的扫描起点
    int traced_point_count = 1;                        // 当前已经确认写入的左边线点数：起始点本身记为 1

    line[0][0] = seed_x;
    line[0][1] = seed_y;
    *first_step_failed = false;                        // 输出标志：仅在 i==1 这一步就完全找不到可走方向时置 true，供外层决定是否触发左右偏移重试

    for (int i = 1; i < max_trace_points; i++)
    {
        int fail_count = 0;                            // 当前步 8 个方向全部不满足模板时，fail_count 会累计到 8，表示这一步无法继续爬线

        if (classification_with_bottom_limit(line[i - 1][0], line[i - 1][1], 0, bottom_limit_y) == 2 || classification_with_bottom_limit(line[i - 1][0], line[i - 1][1], 1, bottom_limit_y) == 2 ||
            classification_with_bottom_limit(line[i - 1][0], line[i - 1][1], 2, bottom_limit_y) == 2 || classification_with_bottom_limit(line[i - 1][0], line[i - 1][1], 3, bottom_limit_y) == 2 ||
            classification_with_bottom_limit(line[i - 1][0], line[i - 1][1], 4, bottom_limit_y) == 2 || classification_with_bottom_limit(line[i - 1][0], line[i - 1][1], 5, bottom_limit_y) == 2 ||
            classification_with_bottom_limit(line[i - 1][0], line[i - 1][1], 6, bottom_limit_y) == 2 || classification_with_bottom_limit(line[i - 1][0], line[i - 1][1], 7, bottom_limit_y) == 2)
        {
            if(i == 1)
            {
                *first_step_failed = true;             // 起始点一上来就碰到边界/非法邻域：按你的要求允许改用附近种子再试一次
            }
            break;
        }

        for (int j = 0; j < 8; j++)
        {
            if (classification_with_bottom_limit(line[i - 1][0], line[i - 1][1], (j + search_anchor_direction + 4) % 8, bottom_limit_y) == 1 &&
                classification_with_bottom_limit(line[i - 1][0], line[i - 1][1], (j + search_anchor_direction + 4 + 1) % 8, bottom_limit_y) == 0 &&
                classification_with_bottom_limit(line[i - 1][0], line[i - 1][1], (j + search_anchor_direction + 4 + 2) % 8, bottom_limit_y) == 0)
            {
                direction_now = (j + direction_now + 4 + 1) % 8;
                break;
            }
            else
            {
                fail_count++;
            }
        }

        search_anchor_direction = direction_now;
        if (fail_count == 8)
        {
            if(i == 1)
            {
                *first_step_failed = true;             // 八邻域模板在首步完全不成立：外层可以尝试 seed_x-2 / seed_x+2 的纠偏重试
            }
            break;
        }

        line[i][0] = line[i - 1][0] + Dir[direction_now][0];
        line[i][1] = line[i - 1][1] + Dir[direction_now][1];
        traced_point_count++;
    }

    return traced_point_count;
}

static int trace_right_boundary_from_seed(float line[][2], const float seed_x, const float seed_y, bool *first_step_failed)
{
    const int max_trace_points = 100;                  // 单条边线最大原始爬线点数：与 line[100][2] 数组容量保持一致，避免越界
    const int bottom_limit_y = (int)(seed_y + 1.5f);  // 右边线允许的最低搜索行：保持原逻辑“最多只比起始行低一行”的约束，避免往图像底部误爬
    int direction_now = 2;                             // 右边线当前前进方向：延续你原来右线逆时针搜索的初始方向定义
    int search_anchor_direction = 2;                   // 右边线邻域搜索基准方向：每成功走一步后同步更新，控制下一步的扫描起点
    int traced_point_count = 1;                        // 当前已经确认写入的右边线点数：起始点本身记为 1

    line[0][0] = seed_x;
    line[0][1] = seed_y;
    *first_step_failed = false;                        // 输出标志：仅在 i==1 这一步就完全找不到可走方向时置 true，供外层决定是否触发左右偏移重试

    for (int i = 1; i < max_trace_points; i++)
    {
        int fail_count = 0;                            // 当前步 8 个方向全部不满足模板时，fail_count 会累计到 8，表示这一步无法继续爬线

        if (classification_with_bottom_limit(line[i - 1][0], line[i - 1][1], 0, bottom_limit_y) == 2 || classification_with_bottom_limit(line[i - 1][0], line[i - 1][1], 1, bottom_limit_y) == 2 ||
            classification_with_bottom_limit(line[i - 1][0], line[i - 1][1], 2, bottom_limit_y) == 2 || classification_with_bottom_limit(line[i - 1][0], line[i - 1][1], 3, bottom_limit_y) == 2 ||
            classification_with_bottom_limit(line[i - 1][0], line[i - 1][1], 4, bottom_limit_y) == 2 || classification_with_bottom_limit(line[i - 1][0], line[i - 1][1], 5, bottom_limit_y) == 2 ||
            classification_with_bottom_limit(line[i - 1][0], line[i - 1][1], 6, bottom_limit_y) == 2 || classification_with_bottom_limit(line[i - 1][0], line[i - 1][1], 7, bottom_limit_y) == 2)
        {
            if(i == 1)
            {
                *first_step_failed = true;             // 起始点一上来就碰到边界/非法邻域：按你的要求允许改用附近种子再试一次
            }
            break;
        }

        for (int j = 0; j < 8; j++)
        {
            if (classification_with_bottom_limit(line[i - 1][0], line[i - 1][1], (search_anchor_direction + 4 + 8 - j) % 8, bottom_limit_y) == 1 &&
                classification_with_bottom_limit(line[i - 1][0], line[i - 1][1], (search_anchor_direction + 4 + 8 - j - 1) % 8, bottom_limit_y) == 0 &&
                classification_with_bottom_limit(line[i - 1][0], line[i - 1][1], (search_anchor_direction + 4 + 8 - j - 2) % 8, bottom_limit_y) == 0)
            {
                direction_now = (direction_now + 4 + 8 - j - 1) % 8;
                break;
            }
            else
            {
                fail_count++;
            }
        }

        search_anchor_direction = direction_now;
        if (fail_count == 8)
        {
            if(i == 1)
            {
                *first_step_failed = true;             // 八邻域模板在首步完全不成立：外层可以尝试 seed_x-2 / seed_x+2 的纠偏重试
            }
            break;
        }

        line[i][0] = line[i - 1][0] + Dir[direction_now][0];
        line[i][1] = line[i - 1][1] + Dir[direction_now][1];
        traced_point_count++;
    }

    return traced_point_count;
}

#if TRACK_ARRAY_DEBUG
// 低频打印初始点周围 3x3 二值像素（0=黑，1=白），用于排查八邻域首点极性/邻域不匹配
// tag: 打印标签（L0/R0）；cx,cy: 初始点像素坐标
static void debug_print_seed_3x3(const char* tag, int cx, int cy)
{
    // 约束中心坐标，确保访问 3x3 邻域不会越界
    const int x = clip(cx, 1, LCDW - 2);
    const int y = clip(cy, 1, LCDH - 2);
    // printf("[seed_pix] %s center=(%d,%d)\n", tag, x, y);
    for(int yy = y - 1; yy <= y + 1; yy++)
    {
        // 每行打印 3 个像素值，左到右对应 x-1/x/x+1
        // printf("[seed_pix] %s y=%d : %d %d %d\n",
               // tag, yy, Pixle[yy][x - 1], Pixle[yy][x], Pixle[yy][x + 1]);
    }
}
#endif
/*
void eight_neighborhood(float L_line[][2], int* Lnum, float R_line[][2], int* Rnum, int len)
{
        if(len < 1) len = 1;
        if(len > LCDH - 2) len = LCDH - 2;
        hig = len;
        const int y0 = LCDH - hig - 1; // 起始搜索行 y 坐标（越大越靠近图像底部）
        bool found_L = false;             // 左边线起点是否已经拿到（真值或兜底值都算）
        bool found_R = false;             // 右边线起点是否已经拿到（真值或兜底值都算）
        bool seed_real_L = false;         // 左边线起点是否来自当前帧真实检测，用于决定是否刷新上一帧记忆
        bool seed_real_R = false;         // 右边线起点是否来自当前帧真实检测，用于决定是否刷新上一帧记忆
#if TRACK_ARRAY_DEBUG
        const char* seed_source = "scan"; // 起始点来源：仅调试用，记录本帧首个有效来源
#endif
        static bool has_last_L = false;   // 左边线是否存在“上一帧真实起点”记忆
        static bool has_last_R = false;   // 右边线是否存在“上一帧真实起点”记忆
        static float last_L0[2] = {0.0f, 0.0f}; // 上一次真实左起点坐标（像素）
        static float last_R0[2] = {0.0f, 0.0f}; // 上一次真实右起点坐标（像素）
        static int miss_real_L_frames = 0;      // 左起点连续未真实命中的帧数：超过阈值后清掉左侧历史种子
        static int miss_real_R_frames = 0;      // 右起点连续未真实命中的帧数：超过阈值后清掉右侧历史种子
        int center_seed = LCDW / 2;      // 过渡搜索中心列（优先上一帧中心）
        int row_edge_l = -1;             // 行过渡搜索得到的左边界 x
        int row_edge_r = -1;             // 行过渡搜索得到的右边界 x
        if(has_last_L && has_last_R)
        {
            center_seed = clip((int)((last_L0[0] + last_R0[0]) * 0.5f + 0.5f), 4, LCDW - 4);
        }
        else if(has_last_L)
        {
            center_seed = clip((int)(last_L0[0] + rood_wid * 0.5f + 0.5f), 4, LCDW - 4);
        }
        else if(has_last_R)
        {
            center_seed = clip((int)(last_R0[0] - rood_wid * 0.5f + 0.5f), 4, LCDW - 4);
        }

        // 先按当前行黑白过渡直接找边界，响应比“上一帧兜底”更快
        for(int x = center_seed; x >= 4; x--)
        {
            if(Pixle[y0][x] != Pixle[y0][x - 1])
            {
                row_edge_l = x;
                break;
            }
        }
        for(int x = center_seed + 1; x <= LCDW - 4; x++)
        {
            if(Pixle[y0][x] != Pixle[y0][x - 1])
            {
                row_edge_r = x;
                break;
            }
        }
        if(row_edge_l >= 0 && row_edge_r >= 0 && (row_edge_r - row_edge_l) >= 8)
        {
            L_line[0][0] = row_edge_l;
            R_line[0][0] = row_edge_r;
            found_L = true;
            found_R = true;
            seed_real_L = true;
            seed_real_R = true;
#if TRACK_ARRAY_DEBUG
            seed_source = "row_edge";
#endif
        }

        if(!found_L || !found_R)
        {
        for(int i = 100; i > 0; i--)
        {
          if(Pixle[y0][i] == 0) //  classification(i, LCDH - hig - 1, 6) == 2
          {
            uint8_t num=0;
            for(uint8_t j=0;j<3;j++)
            {
                if(Pixle[y0 - j][i] == 0)
                num++;
            }
            if(num>=2)
                continue;
          }
          else 
          {
                if ((classification(i, y0, 6) == 1 && classification(i + 1, y0, 6) == 1 && classification(i + 2, y0, 6) == 0) || classification(i, y0, 6) == 2)
                    {
                         L_line[0][0] = i + 2;
                         found_L = true;
                         seed_real_L = true;
                         break;
                    }
          }
        }

         for(int i = 60; i < LCDW; i++)
         {
            if (Pixle[y0][i] == 0)
        {
            uint8_t num=0;
            for(uint8_t j=0;j<3;j++)
            {
                if(Pixle[y0 - j][i] == 0)
                num++;
            }
            if(num>=2)
                continue;
        }
        else
        {
                if((classification(i, y0, 2) == 1 && classification(i - 1, y0, 2) == 1 && classification(i - 2, y0, 2) == 0) || classification(i-1, y0, 2) == 2)
                {
                        R_line[0][0] = i - 2;
                        found_R = true;
                        seed_real_R = true;
                        break;
                }
        }
         }
        }

         // 单边有效时不再补另一侧伪边线，直接保留单边输出；
         // 只有在“双边都没找到”时，才允许用上一帧真实起点兜底。
         if(!found_L && !found_R)
         {
#if TRACK_ARRAY_DEBUG
             // 起始点缺失告警：在进入兜底前打印，便于判断是“左缺失/右缺失/双缺失”
             static int seed_missing_dbg_tick = 0; // 起始点缺失打印节流计数器
             if((++seed_missing_dbg_tick % TRACK_ARRAY_DEBUG_INTERVAL) == 0)
             {
                 // printf("[seed_miss] foundL=%d foundR=%d y0=%d center_seed=%d row_edge_l=%d row_edge_r=%d\n",
                        // found_L, found_R, y0, center_seed, row_edge_l, row_edge_r);
             }
#endif
             // 1) 优先回退到上一帧“真实起点”，此分支仅在双边同时缺失时才进入
             if(has_last_L)
                 {
                     L_line[0][0] = last_L0[0];
                 found_L = true;
#if TRACK_ARRAY_DEBUG
                 seed_source = "last_l";
#endif
                 }
             if(has_last_R)
                 {
                     R_line[0][0] = last_R0[0];
                 found_R = true;
#if TRACK_ARRAY_DEBUG
                 seed_source = "last_r";
#endif
             }

             // 2) 最长白列兜底暂时停用：保留代码入口，后续需要时再恢复，避免最长白列中心不准时把搜线起点带偏。

             if(!found_L || !found_R)
                 {
#if TRACK_ARRAY_DEBUG
                // 连“上一帧真实起点”都补不上，说明这一帧确实无可靠起点
                     static int seed_no_start_dbg_tick = 0; // 无起始点打印节流计数器
                     if((++seed_no_start_dbg_tick % TRACK_ARRAY_DEBUG_INTERVAL) == 0)
                     {
                     // printf("[seed_fail] no_start_point y0=%d lwline=%d has_last_L=%d has_last_R=%d\n",
                            // y0, lwline, has_last_L, has_last_R);
                     }
#endif
                     *Lnum = 0;
                     *Rnum = 0;
                     return;
                 }
             }

         if(found_L)
         {
             L_line[0][1] = y0;            // 左边线起点 y：只有左起点真实存在或兜底成功时才写入
         }
         if(found_R)
         {
             R_line[0][1] = y0;            // 右边线起点 y：只有右起点真实存在或兜底成功时才写入
         }
         // 只把“当前帧真实检测到的起点”写回记忆，避免假补线把下一帧搜索中心带偏
         if(seed_real_L)
         {
         last_L0[0] = L_line[0][0];
         last_L0[1] = L_line[0][1];
             has_last_L = true;
             miss_real_L_frames = 0;     // 左侧当前帧已拿到真实起点，重置连续丢失计数
         }
         else
         {
             miss_real_L_frames++;       // 左侧当前帧未拿到真实起点，累计丢失帧数
             if(miss_real_L_frames > EDGE_SEED_KEEP_MISS_FRAMES)
             {
                 has_last_L = false;     // 左侧历史种子过期：避免旧左边线把下一帧中心拖偏
             }
         }
         if(seed_real_R)
         {
         last_R0[0] = R_line[0][0];
         last_R0[1] = R_line[0][1];
             has_last_R = true;
             miss_real_R_frames = 0;     // 右侧当前帧已拿到真实起点，重置连续丢失计数
         }
         else
         {
             miss_real_R_frames++;       // 右侧当前帧未拿到真实起点，累计丢失帧数
             if(miss_real_R_frames > EDGE_SEED_KEEP_MISS_FRAMES)
             {
                 has_last_R = false;     // 右侧历史种子过期：避免旧右边线把下一帧中心拖偏
             }
         }


         L_C = found_L ? 1 : 0;            // 左边线原始点数：无左起点时直接记 0
         R_C = found_R ? 1 : 0;            // 右边线原始点数：无右起点时直接记 0

         int Direction_L = 6, Direction_R = 2;
         int L_Direction = 6, R_Direction = 2;
         int L_amount = 100, R_amount = 100;

      for(uint8_t i=1; found_L && i<L_amount; i++)
      {
        uint8_t cishu=0;
         if (classification(L_line[i - 1][0], L_line[i - 1][1], 0) == 2 || classification(L_line[i - 1][0], L_line[i - 1][1], 1) == 2 ||
             classification(L_line[i - 1][0], L_line[i - 1][1], 2) == 2 || classification(L_line[i - 1][0], L_line[i - 1][1], 3) == 2 ||
             classification(L_line[i - 1][0], L_line[i - 1][1], 4) == 2 || classification(L_line[i - 1][0], L_line[i - 1][1], 5) == 2 ||
             classification(L_line[i - 1][0], L_line[i - 1][1], 6) == 2 || classification(L_line[i - 1][0], L_line[i - 1][1], 7) == 2) break;
             
        for(uint8_t j=0;j<8;j++)
        {
                //左线顺时针扫线
          if (classification(L_line[i - 1][0], L_line[i - 1][1], (j + L_Direction + 4) % 8) == 1 &&
              classification(L_line[i - 1][0], L_line[i - 1][1], (j + L_Direction + 4 + 1) % 8) == 0 &&
              classification(L_line[i - 1][0], L_line[i - 1][1], (j + L_Direction + 4 + 2) % 8) == 0)
        {
             Direction_L = (j + Direction_L + 4 + 1) % 8;
             break;
        }
          else
           cishu++;     
        }
        L_Direction=Direction_L;
        if(cishu == 8)
        {
            //printf("八邻域失败:%d",i);
                break;
        }
        else
        {
                L_line[i][0] = L_line[i-1][0] + Dir[L_Direction][0];
                L_line[i][1] = L_line[i-1][1] + Dir[L_Direction][1];
        }
               L_C++;

        }

        for (int i = 1; found_R && i < R_amount; i++)
{
        int cishu = 0;

        if (classification(R_line[i - 1][0], R_line[i - 1][1], 0) == 2 || classification(R_line[i - 1][0], R_line[i - 1][1], 1) == 2 ||
            classification(R_line[i - 1][0], R_line[i - 1][1], 2) == 2 || classification(R_line[i - 1][0], R_line[i - 1][1], 3) == 2 ||
            classification(R_line[i - 1][0], R_line[i - 1][1], 4) == 2 || classification(R_line[i - 1][0], R_line[i - 1][1], 5) == 2 ||
            classification(R_line[i - 1][0], R_line[i - 1][1], 6) == 2 || classification(R_line[i - 1][0], R_line[i - 1][1], 7) == 2) break;
        for (int j = 0;j < 8;j++)
    {
        if (classification(R_line[i - 1][0], R_line[i - 1][1], (R_Direction + 4 + 8 - j) % 8) == 1 &&
            classification(R_line[i - 1][0], R_line[i - 1][1], (R_Direction + 4 + 8 - j - 1) % 8) == 0 &&
            classification(R_line[i - 1][0], R_line[i - 1][1], (R_Direction + 4 + 8 - j - 2) % 8) == 0)
        {
            Direction_R = (Direction_R + 4 + 8 - j - 1) % 8;
            break;
        }
        else
            cishu++;
    }
        R_Direction = Direction_R;

        if (cishu == 8)
    {
        break;
    }
        else
    {
        R_line[i][0] = R_line[i - 1][0] + Dir[Direction_R][0];
        R_line[i][1] = R_line[i - 1][1] + Dir[Direction_R][1];
    }
    R_C++;

}
        int pair_num = (L_C < R_C) ? L_C : R_C; // 左右边线可对齐比较的最大点数（按步进序号）
        for(int i = 0; i < pair_num; i++)
        {
            const float dy_pair = fabsf(L_line[i][1] - R_line[i][1]);     // 同序号左右点的纵向距离（像素）
            const float dx_pair = R_line[i][0] - L_line[i][0];            // 同序号左右点的横向间距（像素）
            if(dy_pair <= EDGE_MERGE_MAX_Y_DIFF && dx_pair <= EDGE_MERGE_MIN_GAP)
            {
                L_C = i;
                R_C = i;
                break;
            }
        }

*Lnum = L_C;
*Rnum = R_C;

#if TRACK_ARRAY_DEBUG
// 八邻域“原始爬线点数”低频打印：用于核对重采样前左右边线是否已经爬出足够点数
static int eight_raw_dbg_tick = 0; // 八邻域点数打印计数器（按函数调用次数累计）
if((++eight_raw_dbg_tick % TRACK_ARRAY_DEBUG_INTERVAL) == 0)
{
    // printf("[eight_raw] Lnum_raw=%d Rnum_raw=%d start_y=%d\n", *Lnum, *Rnum, LCDH - hig - 1);
    // printf("[eight_raw] seed_source=%s foundL=%d foundR=%d L0=%.1f R0=%.1f d=%.1f\n",
           // seed_source, found_L, found_R, L_line[0][0], R_line[0][0], fabs(L_line[0][0] - R_line[0][0]));
    // printf("[eight_raw] center_seed=%d row_edge_l=%d row_edge_r=%d hasLastL=%d hasLastR=%d missL=%d missR=%d\n",
           // center_seed, row_edge_l, row_edge_r, has_last_L, has_last_R, miss_real_L_frames, miss_real_R_frames);
    // 同时打印左右初始点周围 3x3 像素，判断首点附近黑白分布是否符合八邻域规则
    debug_print_seed_3x3("L0", (int)(L_line[0][0] + 0.5f), (int)(L_line[0][1] + 0.5f));
    debug_print_seed_3x3("R0", (int)(R_line[0][0] + 0.5f), (int)(R_line[0][1] + 0.5f));
}
#endif

}
*/

void eight_neighborhood(float L_line[][2], int* Lnum, float R_line[][2], int* Rnum, int len)
{
    higl = clip(len, 1, LCDH - 2);                        // 左边线起始搜索高度：允许在“找不到种子”时每次上移 10 行再试
    higr = clip(len, 1, LCDH - 2);                        // 右边线起始搜索高度：和左侧独立维护，避免一侧抬高后把另一侧也拖着上移
    const int max_seed_hig = clip(len + 50, 1, LCDH - 2);// 起始点向上补找上限：最多只比原始搜索行再高 30 像素，符合你刚才限定的范围
    bool left_seed_found = false;                         // 左边线起始点是否找到：未找到时直接输出 0 点，避免沿用脏数组
    bool right_seed_found = false;                        // 右边线起始点是否找到：未找到时直接输出 0 点，避免沿用脏数组

    L_line[0][0] = 0.0f;
    L_line[0][1] = 0.0f;
    R_line[0][0] = 0.0f;
    R_line[0][1] = 0.0f;

    while(true)
    {
        L_line[0][0] = 0.0f;
        L_line[0][1] = 0.0f;
        R_line[0][0] = 0.0f;
        R_line[0][1] = 0.0f;

        left_seed_found = find_left_seed_with_retry(&L_line[0][0], &L_line[0][1], &higl, max_seed_hig);   // 左边线种子搜索：保留你“左侧单独上移 10 行补找”的想法，并修掉中途 break 后不再上移的问题
        right_seed_found = find_right_seed_with_retry(&R_line[0][0], &R_line[0][1], &higr, max_seed_hig);// 右边线种子搜索：保留你“右侧单独上移 10 行补找”的想法，并修掉中途 break 后不再上移的问题
        if(!(left_seed_found && right_seed_found))
        {
            break;
        }

        const float seed_pair_x_gap = fabsf(R_line[0][0] - L_line[0][0]); // 左右起点横向距离：只用 160x120 搜线坐标，不参与红块 320 坐标映射
        if(seed_pair_x_gap >= EDGE_SEED_PAIR_MIN_X_GAP)
        {
            break;
        }
        if(higl + 10 > max_seed_hig && higr + 10 > max_seed_hig)
        {
            left_seed_found = false;                        // 已到上移上限仍过近：这对起点按没找到处理，避免爬到同一条边/红块
            right_seed_found = false;
            L_line[0][0] = 0.0f;
            L_line[0][1] = 0.0f;
            R_line[0][0] = 0.0f;
            R_line[0][1] = 0.0f;
            break;
        }

        higl = clip(higl + 10, 1, max_seed_hig);             // 左右起点距离过近：整对起点上移 10 行，复用现有补找思路
        higr = clip(higr + 10, 1, max_seed_hig);
    }
    L_C = 0;
    R_C = 0;
    bool left_first_step_failed = false;                                  // 左边线首步失败标志：仅当 i==1 就失效时才允许触发起始点纠偏重试
    bool right_first_step_failed = false;                                 // 右边线首步失败标志：仅当 i==1 就失效时才允许触发起始点纠偏重试

    if(left_seed_found)
    {
        const float seed_left_x = L_line[0][0];                           // 左边线原始起始点 x：沿用你现有“从 100 往左扫”的结果
        const float seed_left_y = L_line[0][1];                           // 左边线原始起始点 y：允许比右侧更高，匹配你现在的 higl 设计
        L_C = trace_left_boundary_from_seed(L_line, seed_left_x, seed_left_y, &left_first_step_failed);
        if(left_first_step_failed)
        {
            L_C = retry_left_boundary_after_first_step_fail(L_line, seed_left_x, seed_left_y);
        }
    }

    if(right_seed_found)
    {
        const float seed_right_x = R_line[0][0];                          // 右边线原始起始点 x：沿用你现有“从 60 往右扫”的结果
        const float seed_right_y = R_line[0][1];                          // 右边线原始起始点 y：允许比左侧更高，匹配你现在的 higr 设计
        R_C = trace_right_boundary_from_seed(R_line, seed_right_x, seed_right_y, &right_first_step_failed);
        if(right_first_step_failed)
        {
            R_C = retry_right_boundary_after_first_step_fail(R_line, seed_right_x, seed_right_y);
        }
    }

    *Lnum = L_C;
    *Rnum = R_C;
}
/************************************逆透视***********************************/
void touxian(float Line[][2],int* num)
{
    for(int i=0;i<*num;i++)
    {
      int x=0,y=0;
      x = Xrot_point(Line[i][0], Line[i][1]);
      y = Yrot_point(Line[i][0], Line[i][1]);
      if(x >= 0 && x < LCDW && y >= 0 && y < LCDH)
      {
       Line[i][0] = (float)x;
       Line[i][1] = (float)y;
      }
      else
      {
       *num=i;
       break;
      }
    }
}

/*************************************************等距重采样******************************************/
/*
void resample_points(float Line[][2],int num,float Line_new[][2],int* num_new,float dist)
{ 
    // 输入无效直接返回空，避免沿用历史脏数据
    if(num <= 0 || num_new == nullptr)
    {
        if(num_new) *num_new = 0;
        return;
    }

    // 输出点数上限（该函数用于中线，最多 50 点）
    int out_cap = *num_new;
    if(out_cap > 50) out_cap = 50;
    if(out_cap <= 0)
    {
        *num_new = 0;
        return;
    }

    // 重采样间距下限保护（单位：像素）
    const float step = (dist < 1e-3f) ? 1.0f : dist;
    // 弧长累加器：记录“距离下一个采样点还差多少”
    float acc_len = 0.0f;
    // 当前已写入的输出点数
    int len = 1;

    // 第一个点直接保留，保证边线起点稳定
    Line_new[0][0] = Line[0][0];
    Line_new[0][1] = Line[0][1];

    for(int i = 1; i < num && len < out_cap; i++)
    {
        // 当前线段起点坐标
        float sx = Line[i - 1][0];
        // 当前线段起点坐标
        float sy = Line[i - 1][1];
        // 当前线段终点坐标
        float ex = Line[i][0];
        // 当前线段终点坐标
        float ey = Line[i][1];

        float dx = ex - sx;
        float dy = ey - sy;
        float seg_len = sqrtf(dx * dx + dy * dy); // 当前线段长度（像素）
        if(seg_len < 1e-6f)
        {
            continue;
        }

        // 一条线段内可能产生多个等距采样点，循环直到该线段被“吃完”
        while(len < out_cap && (acc_len + seg_len) >= step)
        {
            const float remain = step - acc_len;     // 到下一个采样点还需要的长度
            const float t = remain / seg_len;        // 在线段上的插值比例[0,1]
            const float nx = sx + t * dx;            // 新采样点 x
            const float ny = sy + t * dy;            // 新采样点 y

            Line_new[len][0] = nx;
            Line_new[len][1] = ny;
            len++;

            // 采样点成为新的线段起点，继续尝试在本线段内取下一个点
            sx = nx;
            sy = ny;
            dx = ex - sx;
            dy = ey - sy;
            seg_len = sqrtf(dx * dx + dy * dy);
            acc_len = 0.0f;
            if(seg_len < 1e-6f)
            {
                break;
            }
        }

        // 本线段未满一个采样间距的残余长度，带到下一线段继续累加
        acc_len += seg_len;
    }

    *num_new = len;

}

void resample_points2(float Line[][2],int num,float Line_new[][2],int* num_new,float dist)
{ 
    // 输入无效直接返回空，避免沿用历史脏数据
    if(num <= 0 || num_new == nullptr)
    {
        if(num_new) *num_new = 0;
        return;
    }

    // 输出点数上限（该函数用于边线，最多 100 点）
    int out_cap = *num_new;
    if(out_cap > 100) out_cap = 100;
    if(out_cap <= 0)
    {
        *num_new = 0;
        return;
    }

    // 重采样间距下限保护（单位：像素）
    const float step = (dist < 1e-3f) ? 1.0f : dist;
    // 弧长累加器：记录“距离下一个采样点还差多少”
    float acc_len = 0.0f;
    // 当前已写入的输出点数
    int len = 1;

    // 第一个点直接保留，保证边线起点稳定
    Line_new[0][0] = Line[0][0];
    Line_new[0][1] = Line[0][1];

    for(int i = 1; i < num && len < out_cap; i++)
    {
        // 当前线段起点坐标
        float sx = Line[i - 1][0];
        // 当前线段起点坐标
        float sy = Line[i - 1][1];
        // 当前线段终点坐标
        float ex = Line[i][0];
        // 当前线段终点坐标
        float ey = Line[i][1];

        float dx = ex - sx;
        float dy = ey - sy;
        float seg_len = sqrtf(dx * dx + dy * dy); // 当前线段长度（像素）
        if(seg_len < 1e-6f)
        {
            continue;
        }

        // 一条线段内可能产生多个等距采样点，循环直到该线段被“吃完”
        while(len < out_cap && (acc_len + seg_len) >= step)
        {
            const float remain = step - acc_len;     // 到下一个采样点还需要的长度
            const float t = remain / seg_len;        // 在线段上的插值比例[0,1]
            const float nx = sx + t * dx;            // 新采样点 x
            const float ny = sy + t * dy;            // 新采样点 y

            Line_new[len][0] = nx;
            Line_new[len][1] = ny;
            len++;

            // 采样点成为新的线段起点，继续尝试在本线段内取下一个点
            sx = nx;
            sy = ny;
            dx = ex - sx;
            dy = ey - sy;
            seg_len = sqrtf(dx * dx + dy * dy);
            acc_len = 0.0f;
            if(seg_len < 1e-6f)
            {
                break;
            }
        }

        // 本线段未满一个采样间距的残余长度，带到下一线段继续累加
        acc_len += seg_len;
    }

    *num_new = len;

}
*/

void resample_points2(float pts_in[][2], int num1, float pts_out[][2], int* num2, float dist)
{
    if (num1 <= 1)
    {
        *num2 = 0;
        return;
    }
    pts_out[0][0] = pts_in[0][0];
    pts_out[0][1] = pts_in[0][1];
    int len = 1;
    for (int i = 0; i < num1 - 1 && len < *num2; i++) {
        float x0 = pts_in[i][0];
        float y0 = pts_in[i][1];
        float x1 = pts_in[i + 1][0];
        float y1 = pts_in[i + 1][1];

        do {
            float x = pts_out[len - 1][0];
            float y = pts_out[len - 1][1];

            float dx0 = x0 - x;
            float dy0 = y0 - y;
            float dx1 = x1 - x;
            float dy1 = y1 - y;

            float dist0 = sqrt(dx0 * dx0 + dy0 * dy0);
            float dist1 = sqrt(dx1 * dx1 + dy1 * dy1);

            float r0 = (dist1 - dist) / (dist1 - dist0);
            float r1 = 1 - r0;

            if (r0 < 0 || r1 < 0) break;
            x0 = x0 * r0 + x1 * r1;
            y0 = y0 * r0 + y1 * r1;
            pts_out[len][0] = x0;
            pts_out[len][1] = y0;
            len++;
        } while (len < *num2);
    }
    *num2 = len;
    if (*num2 > 100) {  // 确保不超过数组大小
        *num2 = 100;
    }
}

void resample_points(float pts_in[][2], int num1, float pts_out[][2], int* num2, float dist)
{
    if (num1 <= 1)
    {
        *num2 = 0;
        return;
    }
    pts_out[0][0] = pts_in[0][0];
    pts_out[0][1] = pts_in[0][1];
    int len = 1;
    for (int i = 0; i < num1 - 1 && len < *num2; i++) {
        float x0 = pts_in[i][0];
        float y0 = pts_in[i][1];
        float x1 = pts_in[i + 1][0];
        float y1 = pts_in[i + 1][1];

        do {
            float x = pts_out[len - 1][0];
            float y = pts_out[len - 1][1];

            float dx0 = x0 - x;
            float dy0 = y0 - y;
            float dx1 = x1 - x;
            float dy1 = y1 - y;

            float dist0 = sqrt(dx0 * dx0 + dy0 * dy0);
            float dist1 = sqrt(dx1 * dx1 + dy1 * dy1);

            float r0 = (dist1 - dist) / (dist1 - dist0);
            float r1 = 1 - r0;

            if (r0 < 0 || r1 < 0) break;
            x0 = x0 * r0 + x1 * r1;
            y0 = y0 * r0 + y1 * r1;
            pts_out[len][0] = x0;
            pts_out[len][1] = y0;
            len++;
        } while (len < *num2);
    }
    *num2 = len;
    if (*num2 > 50) {  // 确保不超过数组大小
        *num2 = 50;
    }
}

/************************************求斜率 && 中线***********************************/

float Lin_MID[50][2];
float Lout_MID[50][2];
float Rin_MID[50][2];
float Rout_MID[50][2];
int Lmidnum = 0;
int Lmidnum2 = 0;
int Rmidnum = 0;
int Rmidnum2 = 0;
/*
void get_mid_L(float line_l[][2],int num,float line_mid[][2],int *num2,int approx_num )
{
    const float dist = rood_wid / 2.0f;       // 左边线到中线的法向偏移距离（像素）
    const int max_mid_points = 50;            // 中线数组最大容量（与 line_mid[50][2] 一致）
    int mnum = 0;                             // 已写入的中线点数量（不再强塞底部兜底点）

    if(num2 == nullptr)
    {
        return;
    }
    if(num <= 3)
    {
        *num2 = 0;
        return;
    }

    for(int i = 0; i < num - 1; i++)
    {
        float dx = line_l[clip(i + approx_num, 0, num - 1)][0] - line_l[clip(i - approx_num, 0, num - 1)][0];
        float dy = line_l[clip(i + approx_num, 0, num - 1)][1] - line_l[clip(i - approx_num, 0, num - 1)][1];

        float dn = sqrtf(dx * dx + dy * dy); // 切线向量长度
        if(dn < 1e-6f)
        {
            continue;
        }
        float dn1 = (dn > eps) ? dn : eps;   // 防除 0 保护
        dx /= dn1;                           // 单位切向量 x
        dy /= dn1;                           // 单位切向量 y

        float mid_x = line_l[i][0] - dy * dist; // 左边线法向平移后的中线点 x
        float mid_y = line_l[i][1] + dx * dist; // 左边线法向平移后的中线点 y

        // 统一做边界判断，避免越界点污染中线
        if(mid_x < 0.0f || mid_x > (LCDW - 1) || mid_y < 0.0f || mid_y > (LCDH - 1))
        {
            continue;
        }

        line_mid[mnum][0] = mid_x;            // 当前有效中线点 x
        line_mid[mnum][1] = mid_y;            // 当前有效中线点 y
        mnum++;                               // 中线点计数 +1
        if(mnum >= max_mid_points)
        {
            break;
        }
    }
    *num2 = mnum;
}

void get_mid_R(float line_l[][2],int num,float line_mid[][2],int *num2,int approx_num )
{
    const float dist = rood_wid / 2.0f;       // 右边线到中线的法向偏移距离（像素）
    const int max_mid_points = 50;            // 中线数组最大容量（与 line_mid[50][2] 一致）
    int mnum = 0;                             // 已写入的中线点数量（不再强塞底部兜底点）

    if(num2 == nullptr)
    {
        return;
    }
    if(num <= 3)
    {
        *num2 = 0;
        return;
    }

    for(int i = 0; i < num - 1; i++)
    {
        float dx = line_l[clip(i + approx_num, 0, num - 1)][0] - line_l[clip(i - approx_num, 0, num - 1)][0];
        float dy = line_l[clip(i + approx_num, 0, num - 1)][1] - line_l[clip(i - approx_num, 0, num - 1)][1];

        float dn = sqrtf(dx * dx + dy * dy); // 切线向量长度
        if(dn < 1e-6f)
        {
            continue;
        }
        dx /= dn;                            // 单位切向量 x
        dy /= dn;                            // 单位切向量 y

        float mid_x = line_l[i][0] + dy * dist; // 右边线法向平移后的中线点 x
        float mid_y = line_l[i][1] - dx * dist; // 右边线法向平移后的中线点 y

        // 统一做边界判断，避免越界点污染中线
        if(mid_x < 0.0f || mid_x > (LCDW - 1) || mid_y < 0.0f || mid_y > (LCDH - 1))
        {
            continue;
        }

        line_mid[mnum][0] = mid_x;            // 当前有效中线点 x
        line_mid[mnum][1] = mid_y;            // 当前有效中线点 y
        mnum++;                               // 中线点计数 +1
        if(mnum >= max_mid_points)
        {
            break;
        }
    }
    *num2 = mnum;
}
 */

void get_mid_L(float line[][2], int num, float mid[][2], int* num2, int approx_num)
{
    if (num >= 3)
    {
        int mnum = 1;
        float dist = rood_wid / 2;
        mid[0][0] = LCDW / 2 + 0;
        mid[0][1] = LCDH - 2;
        for (int i = 0; i < num; i++)
        {
            float dx = line[clip(i + approx_num, 0, num - 1)][0] - line[clip(i - approx_num, 0, num - 1)][0];
            float dy = line[clip(i + approx_num, 0, num - 1)][1] - line[clip(i - approx_num, 0, num - 1)][1];
            float dn = sqrt(dx * dx + dy * dy);
            dx /= dn;
            dy /= dn;
            if (line[i][1] + dx * dist > LCDH - 2) continue;
            else
            {
                mid[mnum][0] = line[i][0] - dy * dist;
                mid[mnum][1] = line[i][1] + dx * dist;
            }
            mnum++;
            if (mnum >= 50) break;  // 必须添加这个检查！
        }
        //if (mnum <= 50)
        //{
        *num2 = mnum;
        //}
        //else mnum = 50;

    }
    else
    {
        *num2 = 0;
    }
}


void get_mid_R(float line[][2], int num, float mid[][2], int* num2, int approx_num)
{
    if (num >= 3)
    {
        int mnum = 1;
        float dist = rood_wid / 2;
        mid[0][0] = LCDW / 2 + 0;
        mid[0][1] = LCDH - 2;
        for (int i = 0; i < num; i++)
        {
            float dx = line[clip(i + approx_num, 0, num - 1)][0] - line[clip(i - approx_num, 0, num - 1)][0];
            float dy = line[clip(i + approx_num, 0, num - 1)][1] - line[clip(i - approx_num, 0, num - 1)][1];
            float dn = sqrt(dx * dx + dy * dy);
            dx /= dn;
            dy /= dn;
            if (line[i][1] - dx * dist > LCDH - 2) continue;
            else
            {
                mid[mnum][0] = line[i][0] + dy * dist;
                mid[mnum][1] = line[i][1] - dx * dist;
            }
            mnum++;
            if (mnum >= 50) break;  // 必须添加这个检查！
        }
        //if (mnum <= 50)
        //{
        *num2 = mnum;
        //}
        //else mnum = 50;
    }
    else
    {
        *num2 = 0;
    }


}
    
/*******************************求夹角*************************************/

//求的是变化的角度，而不是这一点切线的角度
void local_angle_points(float pts_in[][2],int num,float angle_out[],int dist)
{
  for(int i=0;i<num;i++)
  {
    if(i<=0 || i>=num-1)
    {
        angle_out[i]=0;
        continue;
    }
    float dx0 = pts_in[i][0] - pts_in[clip(i-dist,0,num-1)][0];
    float dy0 = pts_in[i][1] - pts_in[clip(i-dist,0,num-1)][1];
    float dx1 = pts_in[clip(i+dist,0,num-1)][0] - pts_in[i][0];
    float dy1 = pts_in[clip(i+dist,0,num-1)][1] - pts_in[i][1];

    float dn0 = sqrt(dx0*dx0 + dy0*dy0);
    float dn1 = sqrt(dx1*dx1 + dy1*dy1);
    if(dn0 < 1e-6f || dn1 < 1e-6f)
    {
        angle_out[i]=0;
        continue;
    }

    float cos0 = dx0/dn0;
    float sin0 = dy0/dn0;
    float cos1 = dx1/dn1;
    float sin1 = dy1/dn1;

    angle_out[i] = atan2f(sin1*cos0 - sin0*cos1,cos0*cos1 + sin0*sin1);

  }
}

/*************************角度变化非极大抑制*********************************/

void nms_angle(float angle_in[],int num,float angle_out[],int kernel)
{
    int half = kernel/2;
    for(int i=0;i<num;i++)
    {
        angle_out[i] = angle_in[i];
        for(int j=-half;j<=half;j++)
        {
            if(fabs(angle_in[clip(i+j,0,num-1)])>fabs(angle_out[i]))
            {
                angle_out[i] = 0;
                break;
            }
        }
    }
}
/******************************************求直线和拐点*******************************************/

float ang_L[100], ang_R[100];
int ang_numL = 0, ang_numR = 0;//赋值？？
int ifzhi_L, ifzhi_R;
void guai_points(float Edge[][2], int num, float angle_out[], int* posi, int* if_zhi)
{
    *posi = 0;
    *if_zhi = 1;
     float ang_in[num];
     local_angle_points(Edge, num, ang_in, 5);
     nms_angle(ang_in, num, angle_out, 10);

       for (int i = 0;i < num;i++)
    {
        if (angle_out[i] == 0)continue;
        int im1 = clip(i - 5, 0, num - 1);
        int ip1 = clip(i + 5, 0, num - 1);
        float conf = fabs(angle_out[i]) - (fabs(angle_out[im1]) + fabs(angle_out[ip1])) / 2;//抑制异常点
        if (conf > 1 && conf < 2.1)//conf > 1.05 && conf < 2.0
        {
          //  printf("%d/n",conf);
            *posi = i;
        }
        if (*posi > 0)
        {
            break;
        }
    }
    *if_zhi = 0;
    if(num>25)
    {
     float x1 = Edge[2][0];
     float y1 = Edge[2][1];
     float x2 = Edge[num-3][0];
     float y2 = Edge[num-3][1];

     float dx = x1 - x2;
     float dy = y2 - y1;
     float A = 1/((dx == 0.0f) ? 1e-6f : dx);
     float B = 1/((dy == 0.0f) ? 1e-6f : dy);
     float C = y2/((y1-y2) == 0.0f ? 1e-6f : (y1-y2)) - x2/((x1-x2) == 0.0f ? 1e-6f : (x1-x2));
     float D = 0;

     for(int i=3;i<num-3;i++)
     {
        float x0 = Edge[i][0];
        float y0 = Edge[i][1];
         D += (fabs(A*x0+B*y0+C)*fabs(A*x0+B*y0+C)/(A*A + B*B))/(num - 6);
     }
     // 这里原来每帧打印 D，赛道上会明显拖慢主循环，改为静默计算仅用于判别
       if(D<2.5f)
       {
        *if_zhi = 1;
       }

    }
}

/*********************************元素*********************************************/

//int xunxian_dir = 0;

int yuanhuan = 0, dir_yuanhuan = 0, suo = 0;
int shizi = 0, len_shizi = 0;


int yanshi = 0;
int juli = 0;

static bool is_round_state2_min_error_ready()
{
    return (yuanhuan == 2 && juli > g_round_state3_entry_distance_min); // 圆环2最小误差只看后半段里程门槛，超过后直接启用误差下限
}
static float apply_round_min_error(float lateral_error_px)
{
    if(!is_round_state2_min_error_ready())
    {
        return lateral_error_px; // 非圆环2后半段不改误差，普通巡线/圆环前半段/其他元素保持原控制链
    }

    if(dir_yuanhuan == 1)
    {
        const float min_error_px = kRoundState2ReadyMinErrorLeftPx; // 左圆环后半段最小误差（单位：像素）：确保超过里程后继续给左圆环方向转向量
        if(lateral_error_px < 0.0f || std::fabs(lateral_error_px) < std::fabs(min_error_px))
        {
            return min_error_px; // 左圆环反向或误差过小时，直接恢复到最小正误差
        }
    }
    else if(dir_yuanhuan == -1)
    {
        const float min_error_px = kRoundState2ReadyMinErrorRightPx; // 右圆环后半段最小误差（单位：像素）：确保超过里程后继续给右圆环方向转向量
        if(lateral_error_px > 0.0f || std::fabs(lateral_error_px) < std::fabs(min_error_px))
        {
            return min_error_px; // 右圆环反向或误差过小时，直接恢复到最小负误差
        }
    }

    return lateral_error_px; // 误差方向正确且幅值已经足够时不再放大，避免后半段持续过度内切
}

static float apply_podao_error_limit(float raw_error_px)
{
    if(!is_podao_state_active() || g_podao_error_limit_px <= 0.0f)
    {
        return raw_error_px; // 非坡道状态或限幅关闭时不改误差，避免影响普通巡线和其他元素
    }

    if(raw_error_px > g_podao_error_limit_px)
    {
        return g_podao_error_limit_px; // 坡道右偏误差上限（单位：像素）：限制方向外环输入，避免坡面坏线导致大幅打角
    }
    if(raw_error_px < -g_podao_error_limit_px)
    {
        return -g_podao_error_limit_px; // 坡道左偏误差下限（单位：像素）：与正方向对称，保持坡道转向量可控
    }
    return raw_error_px;
}

static void print_round2_error_debug(float final_error_px, const char* source_tag)
{
#if ROUND2_ERROR_PRINT_ENABLE
    if(yuanhuan != 2)
    {
        return; // 只打印圆环2，避免普通巡线/圆环1/圆环3刷屏
    }
    static int round2_error_print_tick = 0; // 圆环2误差打印节流计数（单位：图像帧）：只在圆环2状态内累计，降低终端输出对实时性的影响
    const int interval = (ROUND2_ERROR_PRINT_INTERVAL > 0) ? ROUND2_ERROR_PRINT_INTERVAL : 1;
    if((++round2_error_print_tick % interval) != 1)
    {
        return;
    }
    const char* round_dir_text = (dir_yuanhuan > 0) ? "左圆环" : ((dir_yuanhuan < 0) ? "右圆环" : "未知圆环");
    const char* track_side_text = (xunxian_dir < 0) ? "左侧线" : ((xunxian_dir > 0) ? "右侧线" : "无控制侧");
    printf("圆环2调试：绕行方向=%s，巡线侧=%s，误差=%.1f，里程=%d，来源=%s\n",
           round_dir_text,
           track_side_text,
           final_error_px,
           juli,
           (source_tag != nullptr) ? source_tag : "未知");
    fflush(stdout);
#else
    (void)final_error_px;
    (void)source_tag;
#endif
}

int banmacishu = 0;
int qipao = 0;
int qipaojuli = 0;

int luzhang = 0;
int luzhangjuli = 0;
int dir_luzhang = 0;
int g_luzhang_detect_block_after_raoxing_active = 0; // 绕行结束后路障判定冷却标志：1=当前只累计冷却里程，不允许进入新路障
int g_luzhang_detect_block_after_raoxing_juli = 0; // 绕行结束后路障判定冷却已累计里程（单位：左右编码器绝对步数和）

enum
{
    PODAO_NONE = 0,     // 未检测到坡道：完全走原逆透视和原中线流程
    PODAO_DETECTED = 1, // 已检测到坡道：开始关闭逆透视并累计进入坡道里程
    PODAO_ON = 2,       // 坡道上：持续使用左右边线平均中线，避免逆透视在坡面变形
    PODAO_END = 3,      // 结束坡道：保持短距离非逆透视缓冲，里程到达后恢复正常流程
};
int podao = 0;
int pochang = 0;
int poyanshi = 0;
int podao_tof_distance = 0; // 最近一次坡道 TOF 原始距离读数（单位：DL1X in_distance_raw 原始值）：用于调试阈值，不参与其他状态机
uint8_t g_podao_no_perspective = 0; // 坡道非逆透视标志：1=本帧搜线跳过 touxian()，并优先用左右边线平均生成中线

int beep_flag = 0;
int g_beep_hold_frames = 0; // 蜂鸣器保持帧数（单位：图像帧）：元素触发后维持若干帧高电平，避免报警声太短听不见

int jian = 0, jianms = 0;
int g_shizi_search_h_debug = -1;        // 十字二次搜线起始高度（单位：逆透视图像行号，-1 表示本帧未触发十字重搜）
int g_shizi_corner_idx_debug = -1;      // 十字用于反算起始高度的拐点索引（单位：点序号，-1 表示未使用拐点）
int g_shizi_corner_side_debug = 0;      // 十字起始高度来源侧别（-1=左拐点，1=右拐点，0=默认中心）
int g_round_state2_edge_pts_debug = 0;  // 圆环状态1->2当前用于判定的恢复侧边线点数（单位：点）

static void trigger_beep_event(int hold_frames, const char* element_name)
{
#if BEEP_ELEMENT_PRINT_ENABLE
    if(element_name != nullptr)
{
        printf("蜂鸣器响：判断到%s\n", element_name); // 蜂鸣事件中文提示：只在事件触发瞬间打印一次，不在保持响期间刷屏
        fflush(stdout);                             // 立即刷新终端输出：避免板端 stdout 缓冲导致实车调试时看不到提示
    }
#else
    (void)element_name;                             // 关闭中文打印时保留参数，避免改动所有蜂鸣调用点
#endif
    const int safe_hold_frames = (hold_frames > 0) ? hold_frames : 1; // 最小保持 1 帧：保证事件触发时至少会响一拍
    beep_flag = 1;                                                     // 立即置蜂鸣器标志：本帧 if_beep() 就会输出高电平
    g_beep_hold_frames = safe_hold_frames;                             // 记录剩余报警保持时间：后续统一由 if_beep() 递减并自动关闭
}

static void clear_outtrack_state_for_protect_state()
{
    current_out_of_track = false; // 保护状态内禁止出界：清掉当前帧出界标志，避免短线/特殊元素误触发停车
    out_of_track = false; // 保护状态内禁止出界：清掉最终出界标志，只影响 stop_test 的出界判定
    out_of_track_counter = 0; // 保护状态内禁止出界：连续出界计数归零，离开保护状态后重新累计
}

static int get_main_search_start_row()
{
    return clip(NORMAL_SEARCH_START_ROW, 0, LCDH - 1); // 主搜线固定使用普通起始行；红块只在起始点落入 ROI 框时局部重搜
}

static bool is_yuanhuan_entry_candidate()
{
    // 圆环入环候选：一侧边线仍近似直线，另一侧在图像底部附近已经出现拐点
    // 这个特征和路障入口很像，所以后面的路障判定要先避开这种情况
    return ((ifzhi_L == 1 && ang_numR > 0 && ang_numR < 5) ||
            (ifzhi_R == 1 && ang_numL > 0 && ang_numL < 5));
}

static int get_encoder_step_abs_sum()
{
    int enc_l_abs = incremental_pid.encoder_left;   // 左编码器当前控制周期增量，先保留原始符号用于取绝对值
    int enc_r_abs = incremental_pid.encoder_right;  // 右编码器当前控制周期增量，先保留原始符号用于取绝对值
    if(enc_l_abs < 0)
    {
        enc_l_abs = -enc_l_abs;
    }
    if(enc_r_abs < 0)
    {
        enc_r_abs = -enc_r_abs;
    }
    return enc_l_abs + enc_r_abs; // 状态机里程累计值：使用绝对值避免转向时左右编码器符号互相抵消
}

static bool is_podao_no_perspective_active()
{
    return (g_podao_no_perspective != 0); // 统一给搜线和中线生成判断，避免多处直接依赖 podao 状态值
}

static bool is_podao_state_active()
{
    return (podao != PODAO_NONE); // 坡道状态机运行中：只用于误差清零、固定速度和屏蔽其他元素，不改变逆透视巡线链路
}

static bool is_raoxing_block_element_detect()
{
    return (luzhang != 0 || g_class_prepare_active != 0 || g_task_mode != TASK_MODE_NONE); // 路障、分类准备和分类任务期间禁止新元素判断，避免绕行状态被圆环/十字/坡道抢走
}

static bool is_podao_entry_allowed_for_frame()
{
    if(!g_podao_enable || podao_tof_type == NO_FIND_DEVICE)
    {
        return false; // 坡道总开关关闭或 TOF 未初始化时，完全不影响原图像主流程
    }
    if(qipao != 0 || chujie != 0)
    {
        return false; // 起跑保护或出界阶段不允许新进坡道，避免和安全/保护状态抢主流程
    }
    if(yuanhuan != 0 || luzhang != 0 || shizi != 0)
    {
        return false; // 圆环、路障、十字属于高优先级元素，不让坡道检测插入改写透视链路
    }
    if(g_task_mode != TASK_MODE_NONE)
    {
        return false; // 分类绕行阶段已有独立控制策略，坡道只服务普通巡线
    }
    return true;
}

static bool is_podao_tof_enter_hit(int tof_distance)
{
    return (tof_distance >= g_podao_tof_enter_min &&
            tof_distance <= g_podao_tof_enter_max); // TOF 原始距离进入阈值窗口才允许累计确认帧
}

static void reset_podao_state()
{
    podao = PODAO_NONE;             // 坡道状态复位到未检测
    pochang = 0;                    // 坡道当前状态累计里程清零，单位：编码器绝对步数和
    poyanshi = 0;                   // 坡道 TOF 连续确认帧清零，单位：图像帧
    g_podao_no_perspective = 0;     // 恢复正常逆透视搜线
}

static void if_podao()
{
    if(!g_podao_enable || podao_tof_type == NO_FIND_DEVICE)
    {
        reset_podao_state(); // TOF 不可用时必须非致命降级，保持原循迹/逆透视行为
        return;
    }

    if(podao == PODAO_NONE)
    {
        g_podao_no_perspective = 0; // 未进入坡道前仍走原逆透视流程
        if(!is_podao_entry_allowed_for_frame())
        {
            poyanshi = 0; // 当前不是普通巡线窗口时不累计 TOF 确认帧，避免元素状态结束后误触发
            return;
        }

        podao_tof_distance = podao_tof_dev.get_distance(); // 每帧读取一次 DL1X 距离，避免额外增加 PIT 定时器和线程同步
        if(is_podao_tof_enter_hit(podao_tof_distance))
        {
            poyanshi++;
            if(poyanshi >= g_podao_tof_confirm_frames)
            {
                podao = PODAO_DETECTED;
                pochang = 0;
                poyanshi = 0;
                g_podao_no_perspective = 0; // 坡道状态不再关闭逆透视：只保留状态机、固定速度、元素屏蔽和误差清零
                trigger_beep_event(8, "坡道入口"); // 进坡道状态切换瞬间蜂鸣器短响一次：用于实车确认 TOF 已经正式触发坡道流程
            }
        }
        else
        {
            poyanshi = 0;
        }
        return;
    }

    g_podao_no_perspective = 0; // 坡道三个状态内继续保持正常逆透视巡线，只在控制误差层强制清零
    pochang += get_encoder_step_abs_sum(); // 坡道状态推进使用左右轮绝对里程，转向时不会因编码器符号抵消

    if(podao == PODAO_DETECTED && pochang >= g_podao_detect_distance)
    {
        podao = PODAO_ON;
        pochang = 0;
    }
    else if(podao == PODAO_ON && pochang >= g_podao_on_distance)
    {
        podao = PODAO_END;
        pochang = 0;
    }
    else if(podao == PODAO_END && pochang >= g_podao_end_distance)
    {
        trigger_beep_event(12, "坡道结束"); // 出坡道并恢复正常逆透视前蜂鸣器响一次：用于确认坡道状态机已经走完
        reset_podao_state(); // 坡道结束缓冲里程走完后，下一帧恢复 touxian() 逆透视和原中线生成
    }
}

static bool build_podao_mid_from_edges()
{
    if(!is_podao_no_perspective_active())
    {
        return false; // 非坡道状态不接管中线，原 Lout_MID/Rout_MID 生成流程保持不变
    }

    int mid_count = (Lnum2 < Rnum2) ? Lnum2 : Rnum2; // 左右边线平均必须两侧同索引都有点，取较短一侧点数
    if(mid_count > 50)
    {
        mid_count = 50; // Lout_MID/Rout_MID 缓存固定 50 点，防止写越界
    }
    if(mid_count < g_podao_min_edge_points)
    {
        return false; // 边线太短时不强行平均，交回原有中线函数兜底
    }

    for(int i = 0; i < mid_count; i++)
    {
        const float mid_x = (L_out[i][0] + R_out[i][0]) * 0.5f; // 坡道中线 x：左右边线同序点横向平均
        const float mid_y = (L_out[i][1] + R_out[i][1]) * 0.5f; // 坡道中线 y：左右边线同序点纵向平均
        Lout_MID[i][0] = mid_x;
        Lout_MID[i][1] = mid_y;
        Rout_MID[i][0] = mid_x;
        Rout_MID[i][1] = mid_y;
    }
    Lmidnum = mid_count;  // 原始中线点数同步为坡道平均点数，便于调试打印保持一致
    Rmidnum = mid_count;  // 原始中线点数同步为坡道平均点数，便于调试打印保持一致
    Lmidnum2 = mid_count; // 左控制中线有效点数：坡道时左右控制侧共用同一条平均中线
    Rmidnum2 = mid_count; // 右控制中线有效点数：坡道时左右控制侧共用同一条平均中线
    return true;
}

static void debug_print_podao_state()
{
    if(!g_podao_debug_print_enable)
    {
        return; // 坡道调试打印关闭时不做任何终端输出，避免影响比赛运行实时性
    }

    const int safe_interval = (g_podao_debug_print_interval > 0) ? g_podao_debug_print_interval : 1; // 防止间隔被误设为 0 导致取模异常
    static int podao_dbg_tick = 0; // 坡道调试打印节流计数器（单位：图像帧）：只服务终端低频输出
    if((++podao_dbg_tick % safe_interval) != 0)
    {
        return;
    }

    printf("[podao_dbg] st=%d tof_type=%d tof=%d confirm=%d dist=%d no_ipm=%d py=%d L=%d R=%d LM=%d RM=%d\r\n",
           podao,
           (int)podao_tof_type,
           podao_tof_distance,
           poyanshi,
           pochang,
           (int)g_podao_no_perspective,
           get_active_preview_index(),
           Lnum2,
           Rnum2,
           Lmidnum2,
           Rmidnum2);
}

static bool is_yuanhuan_state2_ready()
{
    if(dir_yuanhuan == 1)
    {
        g_round_state2_edge_pts_debug = Rnum2; // 右圆环时记录右侧恢复边线点数，便于判断为何迟迟进不了状态2
        return (Rnum2 > 10); //Rnum2 > 10// 右圆环：等待右侧重新出现足够长的有效边线，再切到状态2
    }
    if(dir_yuanhuan == -1)
    {
        g_round_state2_edge_pts_debug = Lnum2; // 左圆环时记录左侧恢复边线点数，便于判断为何迟迟进不了状态2
        return (Lnum2 > 10); // 左圆环：等待左侧重新出现足够长的有效边线，再切到状态2
    }
    g_round_state2_edge_pts_debug = 0; // 无圆环方向时清零调试值，避免沿用上一帧
    return false;
}

static void debug_print_element_state()
{
#if ELEMENT_STATE_DEBUG
    static int element_dbg_tick = 0; // 元素调试打印节流计数器：避免终端刷屏影响主循环
    if((++element_dbg_tick % ELEMENT_STATE_DEBUG_INTERVAL) != 0)
    {
        return;
    }

    const int lukuan_yumao = (Lnum2 > yumao && Rnum2 > yumao) ?
        (int)fabs(L_out[yumao][0] - R_out[yumao][0]) : -1; // 预瞄层对应的赛道宽度，-1 表示当前无法计算
    const int round_candidate = is_yuanhuan_entry_candidate() ? 1 : 0;      // 当前帧是否满足圆环入口候选特征
    const int round_state2_ready = is_yuanhuan_state2_ready() ? 1 : 0;      // 当前帧是否满足圆环状态1->状态2的边线恢复条件
    const int active_side = get_active_tracking_side();                      // 当前帧边线质量推导出的推荐控制侧

    // printf("[elem_dbg] yh=%d dirYH=%d yh_juli=%d yh2=%d yh_pts=%d lz=%d dirLZ=%d sz=%d sh=%d sc=%d ss=%d ifzhiL=%d ifzhiR=%d angL=%d angR=%d yhc=%d lukuan=%d rawL=%d rawR=%d Lnum2=%d Rnum2=%d xdir=%d act=%d qipao=%d banma=%d\n",
           // yuanhuan,
           // dir_yuanhuan,
           // juli,
           // round_state2_ready,
           // g_round_state2_edge_pts_debug,
           // luzhang,
           // dir_luzhang,
           // shizi,
           // g_shizi_search_h_debug,
           // g_shizi_corner_idx_debug,
           // g_shizi_corner_side_debug,
           // ifzhi_L,
           // ifzhi_R,
           // ang_numL,
           // ang_numR,
           // round_candidate,
           // lukuan_yumao,
           // Lnum,
           // Rnum,
           // Lnum2,
           // Rnum2,
           // xunxian_dir,
           // active_side,
           // qipao,
           // banmacishu);
#endif
}

//减速
void jiansu()
{
    if(banmacishu>=1 && jian==0)
    {
        jianms++;
    }
    if(jianms>500)
    {
        jian=1;
        jianms=0;
    }
}

//斑马线
void if_banmaxian()
{
   uint8 tiaobian = 0;
   for(int i=5;i<155;i++)
   {
      if(Pixle[LCDH-36][i]==1 && Pixle[LCDH-36][i+1]==0)
      {
          tiaobian++;
      }
   }
   if(tiaobian>=8 && qipao==0)
   {
       qipao=1;                    // 斑马线命中后立刻进入起跑/跨线保护状态：避免同一条斑马线被连续多帧重复计数
       qipaojuli=0;                // 每次新命中斑马线都重新开始累计保护里程：防止沿用上一次残留里程
       banmacishu++;               // 斑马线计数在“命中瞬间”加一：第一次开始跑，第二次停车，保持你要的逻辑
   }
}

//路障
void if_luzhang()
{
   // printf("3");
   // printf("1");
    if(luzhang==1)
    {
        //int yumaobeifen = yumao;
        yumao = 13;
        luzhangjuli += get_encoder_step_abs_sum(); // 路障状态内优先累计退出里程：即使红色块消失或圆环候选成立，也必须能正常退出路障
        if(luzhangjuli>=4000) 
        {
            yumao = yumaobeifen;
            luzhang=0;
            luzhangjuli=0;
            dir_luzhang=0;
            g_luzhang_detect_block_after_raoxing_active = 1; // 路障绕行结束后进入路障判定冷却，防止同一红色障碍再次触发
            g_luzhang_detect_block_after_raoxing_juli = 0;   // 冷却里程从绕行结束当帧重新开始累计
        }
        return; // 已经在路障状态时只维护绕行里程和退出，不再重新跑入口判定
    }
    if(g_luzhang_detect_block_after_raoxing_active)
    {
        g_luzhang_detect_block_after_raoxing_juli += get_encoder_step_abs_sum(); // 绕行结束冷却期间只累计里程，不做红色/拐点入口判定
        if(g_luzhang_detect_block_after_raoxing_juli < g_luzhang_detect_block_after_raoxing_distance)
        {
            return; // 冷却里程未到，禁止判新路障
        }
        g_luzhang_detect_block_after_raoxing_active = 0; // 冷却完成后恢复正常路障入口判定
        g_luzhang_detect_block_after_raoxing_juli = 0;
    }
    if(g_class_prepare_active != 0 || g_task_mode != TASK_MODE_NONE)
    {
        return; // 分类准备/绕行期间禁止新路障判断：避免红色分类目标或单边线绕行过程再次误触发路障
    }

    /*
    // 路障入口旧附加条件先停用：当前只用“红色白黑跳变点连接原始边线”一个条件确认路障。
    if(yuanhuan != 0 || shizi != 0 || is_yuanhuan_entry_candidate())
    {
        return;
    }
    if(!has_red_block_for_luzhang())
    {
        //printf("没有红色特征\n");
        //return; // 路障必须同时有红色块特征：避免普通断线、边线缺失或窄路宽误触发路障状态
    }
    */
   /*
    if(Lnum2 <= yumao || Rnum2 <= yumao)
    {
        return;
    }
        */
    /*
    // 路障入口旧几何条件先停用：不再依赖路宽，只保留“红色连边线 + 同侧拐点”的确认方式。
    int lukuan = fabs(L_out[yumao][0] - R_out[yumao][0]);
    //printf("%d\n",lukuan);
    if(ifzhi_L == 1 && ifzhi_R == 0 && lukuan<=60 && luzhang == 0)
    {
         yumaobeifen = yumao;
        //printf("luzhang");
        luzhang = 1;
        trigger_beep_event(LUZHANG_BEEP_HOLD_FRAMES, "左侧路障"); // 左侧路障首次确认时蜂鸣器短响：便于赛道上确认已切入路障绕行状态
        dir_luzhang = 1;
    }

    if(ifzhi_L == 0 && ifzhi_R == 1 && lukuan<=30 && luzhang == 0)
    {
         yumaobeifen = yumao;
       // printf("luzhuang");
        luzhang = 1;
        trigger_beep_event(LUZHANG_BEEP_HOLD_FRAMES, "右侧路障"); // 右侧路障首次确认时蜂鸣器短响：与左侧保持一致，只在状态切入瞬间触发一次
        dir_luzhang = -1;
    }
    */

    const int red_connected_dir = find_luzhang_red_connected_dir(); // 路障红色入口条件：红色白黑跳变点连接哪侧原始边线，1=左边线，-1=右边线，0=未命中
    const bool red_connected_side_has_corner =
        (red_connected_dir > 0 && ang_numL > 0) || (red_connected_dir < 0 && ang_numR > 0); // 路障必须满足同侧边线有拐点：ang_num>0 才是拐点，ifzhi==1 表示直线
    if(red_connected_dir != 0 && red_connected_side_has_corner && luzhang == 0 && yuanhuan == 0)
    {
        const int luzhang_dir = red_connected_dir;      // 路障控制方向改为反向绕开障碍：红点连左边线时右绕，红点连右边线时左绕
        yumaobeifen = yumao;                         // 记录进入路障前的预瞄层：路障结束后恢复原来的巡线预瞄
        luzhang = 1;                                 // 进入路障状态：后续按编码器累计里程退出
        trigger_beep_event(LUZHANG_BEEP_HOLD_FRAMES, (luzhang_dir > 0) ? "左侧路障" : "右侧路障"); // 红色连边线首次确认路障时蜂鸣器短响：便于实车确认触发点
        dir_luzhang = luzhang_dir;                   // 路障方向按巡线策略写入：1=右绕并沿右边线，-1=左绕并沿左边线
    }

}
//圆环
void if_yuanhuan()
{
    if(luzhang != 0)
    {
        return; // 路障状态优先级高于圆环：绕行过程中禁止继续判断或切换圆环状态，避免两个元素状态机互相抢控制
    }
    if(g_task_mode != TASK_MODE_NONE)
    {
        return; // 分类绕行临时接管控制时冻结圆环状态机：不累计圆环里程、不切状态，绕行结束后继续原圆环流程正常出去
    }

    if(is_assistant_control_tune_mode())
    {
        yuanhuan = 0; // 控制环单独联调模式下强制退出圆环状态机：避免静态调参画面误触发圆环入口后改写主流程控制方向
        yuanhuan_pid = 0; // 联调模式下禁用圆环参数档标志：apply_track_pid_profile() 后续只会保留普通巡线档
        xunji_pid = 1; // 联调模式下恢复普通巡线参数档选择位：避免残留“圆环档有效”状态覆盖当前联调参数
        dir_yuanhuan = 0; // 联调模式下清空圆环方向：防止 xunxian_celue() 继续沿用旧入环方向改写 xunxian_dir
        suo = 0; // 联调模式下清空圆环内部锁存：退出联调后下一次重新识别圆环从干净状态开始
        juli = 0; // 联调模式下清空圆环累计里程：避免恢复正常跑车时直接跳圆环状态
        yanshi = 0; // 联调模式下同步清空圆环延时量：防止旧延时状态残留到后续正常元素流程
        return;
    }

    if(luzhang == 0 && yuanhuan == 0 && shizi ==0)
    {
        if(is_yuanhuan_entry_candidate() && ifzhi_L == 1)
        {
           // printf("右圆环入环\n");
            yuanhuan = 1;
            dir_yuanhuan = 1;
            suo = 0;
            juli = 0; // 新一轮圆环入环时清零累计里程，避免上一轮残留里程影响状态切换
        }

        if (is_yuanhuan_entry_candidate() && ifzhi_R == 1)
        {
           // printf("左圆环入环\n");
            yuanhuan = 1;
            dir_yuanhuan = -1;
            suo = 0;
            juli = 0; // 新一轮圆环入环时清零累计里程，避免上一轮残留里程影响状态切换
        }
    }

        if(yuanhuan==1)
        {
            yuanhuan_pid = 1;
            xunji_pid = 0;
            juli += get_encoder_step_abs_sum(); // 圆环状态切换按实际行进里程累计，避免编码器符号互相抵消导致永远达不到阈值
            if(is_yuanhuan_state2_ready() && juli>=2000)
            {
                yuanhuan=2;
                juli=0;
            }
        }

        if(yuanhuan==2)
        { 
        juli += get_encoder_step_abs_sum(); // 圆环内部同样按绝对里程累计，保证状态2->3切换稳定
        int round_state3_opposite_edge_pts = 0; // 当前帧用于状态2->3判定的反方向边线点数：左圆环看右边线 Rnum2，右圆环看左边线 Lnum2
        if(dir_yuanhuan == 1)
        {
            round_state3_opposite_edge_pts = Lnum2; // 左圆环出环时要求右侧边线恢复：按当前状态2控制恢复侧口径取右边线点数
        }
        else if(dir_yuanhuan == -1)
        {
            round_state3_opposite_edge_pts = Rnum2; // 右圆环出环时要求左侧边线恢复：按当前状态2控制恢复侧口径取左边线点数
        }

        if (juli > g_round_state3_entry_distance_min &&
            round_state3_opposite_edge_pts > g_round_state3_opposite_edge_pts_min)
        {
            if (ifzhi_L == 1 || ifzhi_R == 1)
            {
                
                printf("[round] enter_state3 dir=%d juli=%d ifzhiL=%d ifzhiR=%d oppEdgePts=%d\r\n",
                       dir_yuanhuan,
                       juli,
                       ifzhi_L,
                       ifzhi_R,
                       round_state3_opposite_edge_pts); // 圆环状态2切到状态3时打印方向、里程、拐点与反方向边线点数，便于核对新判据是否按预期触发
                       
                yuanhuan = 3;
                juli = 0;
            }
        }
        }   

        if(yuanhuan==3)
        {
            yuanhuan_pid = 0;
            xunji_pid = 1;
            juli += get_encoder_step_abs_sum(); // 出环阶段继续按绝对里程累计，避免低速摆动时里程不增长
#if ELEMENT_STATE_DEBUG
            // std::cout<<"juli: "<< juli <<std::endl;
#endif
            if(juli>10000)
            {
                yuanhuan = 0;
                juli = 0;
                yanshi = 0;
            }
        }
}

//十字

static bool is_shizi_candidate_for_frame()
{
    return ((ang_numL > 0 && ang_numL < 5 && Rnum2 < 8) ||
            (ang_numR > 0 && ang_numR < 5 && Lnum2 < 8) ||
            (ang_numR > 0 && ang_numR < 5 && ang_numL > 0 && ang_numL < 5)); // 十字候选条件：单侧短边+对侧拐点，或双侧同时出现拐点
}

void if_shizi()
{ 
        g_shizi_search_h_debug = -1;       // 每帧进入十字判定前先清空调试值，避免终端沿用上一帧十字搜索高度
        g_shizi_corner_idx_debug = -1;     // 每帧进入十字判定前先清空拐点索引来源
        g_shizi_corner_side_debug = 0;     // 每帧进入十字判定前先清空拐点侧别来源
        if(is_raoxing_block_element_detect())
        {
            return; // 绕行/准备绕行状态禁止十字判断：避免单边线绕行时的短线形态误触发十字
        }
        static uint8_t shizi_confirm_cnt = 0; // 十字候选连续计数：用于抑制单帧丢线导致的误触发
        static uint8_t shizi_exit_confirm_cnt = 0; // 十字第二次候选连续计数：进入后再次稳定检测到十字才退出
        static uint8_t shizi_exit_ready = 0; // 十字退出解锁标志：进入后必须先看到候选消失一次，避免同一次候选被同时当成进和出
        static uint8_t shizi_entry_lock_until_clear = 0; // 十字退出后的再进入锁：退出后必须等候选消失一次，避免同一个出十字候选立刻又触发新入口
        /*
        if(Lnum2 < 2 || Rnum2 < 2)
        {
            if(shizi == 0)
            {
                //printf("边线数量不足，十字失败");
                shizi_confirm_cnt = 0;
            }
            return;
        }
            
        // 以下旧判定先保留为注释参考，不再参与当前十字状态机：
        float road_width = fabs(L_out[0][0] - R_out[0][0]);
        if(road_width<80)
        {
            if(shizi == 0)
            {
               // printf("赛道宽度不够，十字失败");
                shizi_confirm_cnt = 0;
            }
            return;
        }
            
        if(ang_numL>0 && ang_numR>0)
        {
            float angle_diff = fabs(ang_L[ang_numL] - ang_R[ang_numR]);
            
            if(angle_diff>0.5f)
            {
                if(shizi == 0)
                {
                   // printf("角度差别过大，十字失败");
                    shizi_confirm_cnt = 0;
                }
                return;
            }
        }
        */
        const bool shizi_candidate = (luzhang == 0 && yuanhuan == 0) ? is_shizi_candidate_for_frame() : false;
        if(shizi == 0 && !shizi_candidate)
        {
            shizi_entry_lock_until_clear = 0; // 非十字状态下候选已经离开，允许下一次候选作为新的十字入口
        }

        if(luzhang==0 && yuanhuan == 0 && shizi == 0 && !shizi_entry_lock_until_clear)
        {
            if(shizi_candidate)
            {
                if(shizi_confirm_cnt < SHIZI_CONFIRM_FRAMES)
                {
                    shizi_confirm_cnt++;
                }
                if(shizi_confirm_cnt >= SHIZI_CONFIRM_FRAMES)
	               {
	                //printf("十字已检测");
	                shizi = 1;
                    len_shizi = 0; // 第一次检测进入十字时清零累计里程：后续只统计本次十字内部行驶距离
                    shizi_exit_ready = 0; // 进入后先锁住第二次检测，等待候选消失后再允许用下一次候选退出
                    shizi_exit_confirm_cnt = 0; // 清空退出确认计数：避免上一轮十字残留到本轮
                    shizi_entry_lock_until_clear = 0; // 正式进入十字后清掉入口锁，后续只由退出逻辑重新置位
                    trigger_beep_event(10, "进入十字"); // 十字确认进入时蜂鸣器报警：便于实车调试十字状态是否真正触发
                    shizi_confirm_cnt = 0;
                }
            }
            else
            {
                shizi_confirm_cnt = 0;
            }
        }
        else if(shizi == 0)
        {
            shizi_confirm_cnt = 0;
        }

       if (shizi == 1)
       {
            len_shizi += get_encoder_step_abs_sum(); // 十字内部累计里程用双轮绝对值：转向时不会因左右编码器符号不同互相抵消
            if(!shizi_candidate)
            {
                shizi_exit_ready = 1; // 进入后候选已经离开过一次，后续再次检测到候选才允许判定“第二次检测出十字”
                shizi_exit_confirm_cnt = 0;
            }
            else if(shizi_exit_ready)
            {
                if(shizi_exit_confirm_cnt < SHIZI_CONFIRM_FRAMES)
                {
                    shizi_exit_confirm_cnt++;
                }
                if(shizi_exit_confirm_cnt >= SHIZI_CONFIRM_FRAMES)
                {
                    shizi = 0; // 第二次稳定检测到十字候选：认为已经到出十字位置，退出十字状态
                    len_shizi = 0;
                    shizi_confirm_cnt = 0;
                    shizi_exit_confirm_cnt = 0;
                    shizi_exit_ready = 0;
                    shizi_entry_lock_until_clear = 1; // 退出后等候选消失再允许下一次进入，防止同一个出口连续多帧重复触发入口
                    trigger_beep_event(10, "退出十字"); // 出十字时也短响一声：便于实车确认第二次检测已生效
                }
            }
       }
       if(shizi == 1 && len_shizi >= g_shizi_exit_distance_max)
       {
             shizi = 0; // 兜底退出：如果第二次十字候选迟迟没检测到，超过最大里程自动恢复普通循迹
             len_shizi = 0;
             shizi_confirm_cnt = 0;
             shizi_exit_confirm_cnt = 0;
             shizi_exit_ready = 0;
             shizi_entry_lock_until_clear = 1; // 兜底退出后同样等待候选消失，避免超时退出当帧又被重新识别进十字
       }
       if(shizi==1)
       {
       // printf("十字已检测");
            const int h = (len_shizi < 4000) ? (119 - 40) : NORMAL_SEARCH_START_ROW; // 刚进入十字前2000步上移搜线防丢线，之后恢复普通搜线起始行
            g_shizi_corner_idx_debug = -1;  // 固定高度重搜时不再依赖左右拐点索引
            g_shizi_corner_side_debug = 0;  // 固定高度重搜时不再区分左右来源
            g_shizi_search_h_debug = h;     // 记录十字固定重搜高度，便于上位机核对当前是否已切入十字固定搜线逻辑

            eight_neighborhood(L_line, &Lnum, R_line, &Rnum, h);
            cache_raw_track_edges_for_red(); // 十字重搜后也缓存逆透视前原始边线，保证红块贴边排除始终使用原图坐标
            touxian(L_line,&Lnum);
            touxian(R_line,&Rnum);

	            Lnum2 = Lnum * 2;
	            Rnum2 = Rnum * 2;

	            resample_points2(L_line,Lnum,L_out,&Lnum2,3);
	            resample_points2(R_line,Rnum,R_out,&Rnum2,3);
	       }
}


//起跑

 void if_qipao(void)
{
    if (qipao == 1)
    {
        qipaojuli += get_encoder_step_abs_sum(); // 起跑保护里程按左右编码器绝对值累计：避免转向或符号定义不同导致保护时间忽长忽短
    }
    if (qipaojuli >= 14000)
    {
        qipao = 0;
        qipaojuli = 0;
    }
}  

//找边线
void search_bianxian()

{
    const int main_search_start_row = get_main_search_start_row(); // 本帧主搜线起始行：红块正式触发后临时上移，绕行结束后自动恢复
    if(qipao==0) 
    {
        eight_neighborhood(L_line, &Lnum, R_line, &Rnum, main_search_start_row);
        cache_raw_track_edges_for_red(); // 主搜线后、逆透视前缓存原始边线：红块是否连接边线必须用原图坐标判断
        if(!is_podao_no_perspective_active())
        {
            touxian(L_line,&Lnum);
            touxian(R_line,&Rnum);
        }
	        Lnum2 = 100;
	        Rnum2 = 100;
	        resample_points2(L_line,Lnum,L_out,&Lnum2,3);
	        resample_points2(R_line,Rnum,R_out,&Rnum2,3);
        if(is_podao_no_perspective_active())
        {
            return; // 坡道状态保留非逆透视原始边线，不做拐点裁剪，后续直接用左右边线平均成中线
        }
#if TRACK_ARRAY_DEBUG
	        int Lnum2_after_resample = Lnum2; // 左边线：重采样后的点数（拐点裁剪前）
	        int Rnum2_after_resample = Rnum2; // 右边线：重采样后的点数（拐点裁剪前）
#endif

        guai_points(L_out,Lnum2,ang_L,&ang_numL,&ifzhi_L);
        guai_points(R_out,Rnum2,ang_R,&ang_numR,&ifzhi_R);

        if(ang_numL>0)
        {
            Lnum2 = ang_numL;
        }
        if (ang_numR>0)
        {
            Rnum2 = ang_numR;
        }
#if TRACK_ARRAY_DEBUG
        // 低频打印“重采样后 -> 拐点裁剪后”点数变化，定位 Lnum2/Rnum2 变成 1 的原因
        static int resample_cut_dbg_tick = 0; // 打印节流计数器（按帧累计）
        if((++resample_cut_dbg_tick % TRACK_ARRAY_DEBUG_INTERVAL) == 0)
        {
            // printf("[resample_dbg] rawL=%d rawR=%d rsL=%d rsR=%d cutL=%d cutR=%d angL=%d angR=%d\n",
                   // Lnum, Rnum, Lnum2_after_resample, Rnum2_after_resample, Lnum2, Rnum2, ang_numL, ang_numR);
        }
#endif
    }
    else if(qipao==1)
    {
        eight_neighborhood(L_line, &Lnum, R_line, &Rnum, main_search_start_row - 30); // 起跑保护阶段也复用主搜线起点，保证红块触发后的临时上移行为一致
        cache_raw_track_edges_for_red(); // 起跑保护阶段同样缓存原始边线，避免状态切换时红块贴边判断沿用旧帧边线
        if(!is_podao_no_perspective_active())
        {
            touxian(L_line,&Lnum);
            touxian(R_line,&Rnum);
        }
	        Lnum2 = 100; // 起跑保护阶段的重采样容量与正常巡线保持一致：避免因为容量变化带来不同的边线点数分布
	        Rnum2 = 100; // 起跑保护阶段的重采样容量与正常巡线保持一致：保持后续拐点/中线流程参数统一
	        resample_points2(L_line,Lnum,L_out,&Lnum2,3);
	        resample_points2(R_line,Rnum,R_out,&Rnum2,3);
        if(is_podao_no_perspective_active())
        {
            return; // 理论上起跑保护不会进入坡道；这里兜底避免坡道状态下误做逆透视坐标拐点裁剪
        }

	        guai_points(L_out,Lnum2,ang_L,&ang_numL,&ifzhi_L);
	        guai_points(R_out,Rnum2,ang_R,&ang_numR,&ifzhi_R);

        if(ang_numL>0)
        {
            Lnum2 = ang_numL;
        }
        if (ang_numR>0)
        {
            Rnum2 = ang_numR;
        }
    }
}

// 统一计算当前“实际可用的控制侧”：
// -1 表示跟左边线偏移出的中线，1 表示跟右边线偏移出的中线，0 表示当前双侧都无效。
static int get_active_tracking_side()
{
    const bool left_valid = (Lmidnum2 > 0);   // 左中线是否至少有 1 个有效点
    const bool right_valid = (Rmidnum2 > 0);  // 右中线是否至少有 1 个有效点
    const int preview_idx = get_active_preview_index(); // 当前需要达到的预瞄层索引（单位：重采样中线点序号），用于判断旧侧是否真的够得到控制预瞄点
    const bool left_reaches_preview = left_valid && (preview_idx <= 0 || Lmidnum2 > preview_idx);   // 左中线是否足够取到当前 yumao 预瞄点，等于时会被夹尾，按不足处理
    const bool right_reaches_preview = right_valid && (preview_idx <= 0 || Rmidnum2 > preview_idx); // 右中线是否足够取到当前 yumao 预瞄点，等于时会被夹尾，按不足处理
    const int longer_side_switch_margin = (g_preview_longer_side_switch_margin_points > 0) ? g_preview_longer_side_switch_margin_points : 0; // 长边切换裕量局部限幅：负数按 0 处理，避免配置异常反向扩大切换

    if(g_preview_missing_switch_longer_side_enable && left_valid && right_valid)
    {
        if(xunxian_dir == -1 && !left_reaches_preview)
        {
            return (Lmidnum2 > Rmidnum2) ? -1 : 1; // 只有当前左侧够不到预瞄层时才比较长短，避免普通转弯时频繁左右跳
        }
        if(xunxian_dir == 1 && !right_reaches_preview)
        {
            return (Lmidnum2 > Rmidnum2) ? -1 : 1; // 只有当前右侧够不到预瞄层时才比较长短，另一侧明显更长时才切过去
        }
        if(xunxian_dir == -1 && left_reaches_preview && right_reaches_preview &&
           Rmidnum2 >= Lmidnum2 + longer_side_switch_margin)
        {
            return 1; // 两侧都能取到预瞄点时，只有右侧明显更长才从左侧切到右侧，防止弯道中线来回跳
        }
        if(xunxian_dir == 1 && left_reaches_preview && right_reaches_preview &&
           Lmidnum2 >= Rmidnum2 + longer_side_switch_margin)
        {
            return -1; // 两侧都能取到预瞄点时，只有左侧明显更长才从右侧切到左侧，保持普通巡线稳定性
        }
    }

    // 优先保持当前控制侧不变：
    // 只要当前正在使用的这一侧仍然有效，就继续沿用这一侧，
    // 这样图传显示出来的中线就是“当前控制侧偏移出的中线”，而不是每帧按长短来回切。
    if(xunxian_dir == -1 && left_valid)
    {
        return -1;
    }
    if(xunxian_dir == 1 && right_valid)
    {
        return 1;
    }

    if(left_valid && !right_valid)
{
        return -1;
    }
    if(right_valid && !left_valid)
    {
        return 1;
    }
    if(left_valid && right_valid)
    {
        // 仅在系统还没有稳定控制侧时，才回退到“长边优先”作为初始化选择。
        return (Lmidnum2 > Rmidnum2) ? -1 : 1;
    }
    return 0;
}

//巡线策略
void xunxian_celue()
{
    const int active_side = get_active_tracking_side(); // 当前真正可用的控制侧：和显示/误差计算保持一致
    static int class_task_yumao_backup = 0;             // 分类绕行预瞄层备份：左/右绕行开始前记录当前正常 yumao，结束时按路障同思路恢复
    static uint8_t class_task_yumao_saved = 0;          // 分类绕行预瞄层是否已备份：避免任务执行期间每帧重复覆盖备份值
    static uint8_t class_element_state_saved = 0;       // 分类绕行开始时是否已备份圆环/十字状态：绕行结束后恢复原元素状态继续正常出去
    static int class_yuanhuan_backup = 0;               // 分类绕行前圆环状态备份（0/1/2/3）：单位为状态枚举值，只在分类绕行期间保存
    static int class_dir_yuanhuan_backup = 0;           // 分类绕行前圆环方向备份（1=左圆环，-1=右圆环，0=无）：用于恢复圆环巡线方向
    static int class_suo_backup = 0;                    // 分类绕行前圆环内部锁存备份：恢复状态2前段巡线策略所需
    static int class_yuanhuan_juli_backup = 0;          // 分类绕行前圆环累计里程备份（单位：左右编码器绝对步数和）：避免绕行期间把圆环状态推进过头
    static uint8_t class_yuanhuan_pid_backup = 0;       // 分类绕行前圆环 PID 档标志备份：恢复圆环/普通 PID 档选择
    static uint8_t class_xunji_pid_backup = 1;          // 分类绕行前普通巡线 PID 档标志备份：恢复圆环/普通 PID 档选择
    static int class_shizi_backup = 0;                  // 分类绕行前十字状态备份（0/1）：绕行结束后继续按十字状态机退出
    static int class_len_shizi_backup = 0;              // 分类绕行前十字累计里程备份（单位：左右编码器绝对步数和）：避免绕行期间直接超时退出
    g_preview_bias_x = 0;                               // 每帧先清零预瞄点偏置，只有任务/障碍逻辑命中时才施加横向偏移
    g_preview_source_mode = PREVIEW_SOURCE_MID;         // 每帧默认使用中线预瞄点：只有路障/分类绕行时才改成沿单侧边线取点
    if(active_side != 0)
    {
        xunxian_dir = active_side;
    }

    const bool class_prepare_allowed =
        (g_class_prepare_active && g_task_mode == TASK_MODE_NONE && luzhang == 0 && yuanhuan == 0 && shizi == 0); // 只在普通巡线等待 NCNN 结果时提前收近预瞄，不抢圆环/路障/十字
    if(class_prepare_allowed && !class_task_yumao_saved)
    {
        class_task_yumao_backup = yumao;        // 准备态首次生效时备份当前预瞄层，结果返回或红块丢失后按统一恢复逻辑还原
        class_task_yumao_saved = 1;
    }
    if(class_prepare_allowed)
    {
        yumao = g_class_prepare_yumao;          // 红块已确认但分类结果未回时先用近预瞄，让控制点提前变灵敏，减少冲过目标后才绕
    }

    if(yuanhuan == 1)
    {
        //printf("圆环1");
        xunxian_dir = -dir_yuanhuan;
    }

    if(yuanhuan == 2)
    {
      if(juli<yuanhuan2)
      {
        //printf("圆环2");
        if(dir_yuanhuan == 1)
        {
            if(Rnum2>5)
            {
                xunxian_dir = dir_yuanhuan;
            }
            else if(ang_numL==0 && suo==0)
            {
                xunxian_dir = -dir_yuanhuan;
            }
            else
            {
                suo=1;
                xunxian_dir = dir_yuanhuan;
            }
        }

        if(dir_yuanhuan == -1)
        { 
            if(Lnum2>5)
            {
                xunxian_dir = dir_yuanhuan;
            }
            else if(ang_numR==0 && suo==0)
            {
                xunxian_dir = -dir_yuanhuan;
            }
            else
            {
                suo=1;
                xunxian_dir = dir_yuanhuan;
            }
        }
      }
    }
    if(yuanhuan==3)
    {
        //printf("圆环3");
        xunxian_dir = -dir_yuanhuan;
    }
    if(luzhang==1)
    {
        xunxian_dir = dir_luzhang; // 路障绕行方向锁定：避免普通巡线侧每帧覆盖路障状态机给出的绕行方向
        if(dir_luzhang > 0)
        {
            g_preview_source_mode = PREVIEW_SOURCE_RIGHT_EDGE; // 路障右绕时沿右边线取预瞄点：恢复沿边线绕行，让车辆贴绕行侧通过
        }
        else if(dir_luzhang < 0)
        {
            g_preview_source_mode = PREVIEW_SOURCE_LEFT_EDGE; // 路障左绕时沿左边线取预瞄点：与右绕保持对称
        }
    }

    // 推理完成事件只消费一次：g_infer_done 保持为 1，直到“下一红块触发”时在 ROI 逻辑里清零
    static uint8_t infer_event_consumed = 0;
    if(!g_infer_done)
    {
        infer_event_consumed = 0;
    }
    if(g_infer_done && !infer_event_consumed)
    {
        // 大类 -> 任务模式映射（可按实际赛规调整）
        if(g_flag_weapon)
        {
            g_task_mode = TASK_MODE_LEFT;      // 武器类：左绕行
        }
        else if(g_flag_supply)
        {
            g_task_mode = TASK_MODE_RIGHT;     // 补给类：右绕行
        }
        else if(g_flag_vehicle)
        {
            g_task_mode = TASK_MODE_NONE;      // 交通工具类：不做任何分类任务，保持当前圆环/十字/普通巡线逻辑
        }
        else
        {
            g_task_mode = TASK_MODE_NONE;
        }
        g_task_progress = 0;
        infer_event_consumed = 1;
    }

    // 分类任务允许在普通巡线、圆环和十字中接管控制；路障/坡道仍保持更高优先级，避免两个绕行/坡道清零逻辑互相抢控制。
    const bool class_task_can_control =
        (g_task_mode != TASK_MODE_NONE && luzhang == 0 && podao == PODAO_NONE);
    if(g_task_mode != TASK_MODE_NONE && !class_task_can_control)
    {
        if(class_task_yumao_saved)
        {
            yumao = class_task_yumao_backup;       // 被高优先级元素抢占时恢复进入分类准备/任务前的预瞄层，防止后续普通巡线继续短预瞄
            class_task_yumao_saved = 0;
        }
        class_element_state_saved = 0;             // 任务被路障/坡道丢弃时同步放弃元素备份，避免下一次分类误恢复旧状态
        g_task_mode = TASK_MODE_NONE;              // 丢弃被路障/坡道挡住的分类任务，速度决策同步回到对应元素或普通巡线
        g_task_progress = 0;                       // 清空分类任务里程，下一次有效红块重新从 0 开始
        g_class_prepare_active = 0;                // 当前高优先级元素期间不再保持分类准备态，避免元素结束后突然绕行
    }

    // 分类任务优先于普通循迹；为避免和既有元素冲突，这里仅压过普通巡线策略
    if(class_task_can_control)
    {
        if(!class_element_state_saved)
        {
            class_yuanhuan_backup = yuanhuan;             // 首次进入分类绕行时冻结当前圆环状态，绕行结束后再恢复
            class_dir_yuanhuan_backup = dir_yuanhuan;     // 冻结圆环方向，防止绕行期间状态机里程推进后方向上下文丢失
            class_suo_backup = suo;                       // 冻结圆环锁存，恢复状态2前段策略时保持原行为
            class_yuanhuan_juli_backup = juli;            // 冻结圆环里程，避免分类绕行期间把圆环推进到状态3或直接退出
            class_yuanhuan_pid_backup = yuanhuan_pid;     // 冻结 PID 档选择，恢复圆环/普通档位
            class_xunji_pid_backup = xunji_pid;           // 冻结普通巡线 PID 标志，和 yuanhuan_pid 成对恢复
            class_shizi_backup = shizi;                   // 冻结十字状态，绕行结束后继续走十字退出逻辑
            class_len_shizi_backup = len_shizi;           // 冻结十字里程，避免绕行期间直接累计到兜底退出
            class_element_state_saved = 1;
        }
        g_task_progress += get_encoder_step_abs_sum(); // 分类任务执行里程统一按左右编码器绝对值累计：避免转向时符号抵消让任务迟迟不结束

        if(g_task_mode == TASK_MODE_LEFT)
        {
            if(!class_task_yumao_saved)
            {
                class_task_yumao_backup = yumao;       // 首次进入分类左绕时记录正常预瞄层：结束时恢复到进入前的主流程设置
                class_task_yumao_saved = 1;
            }
            yumao = 13;                           // 分类左绕时把预瞄层收近到和路障一致：让识别绕行直接复用路障那套近预瞄控制手感
            xunxian_dir = -1;                     // 分类左绕锁定左侧控制方向：避免普通巡线侧覆盖任务绕行方向
            g_preview_source_mode = PREVIEW_SOURCE_LEFT_EDGE; // 分类左绕恢复沿左边线取预瞄点：控制误差跟随绕行侧边线
        }
        else if(g_task_mode == TASK_MODE_RIGHT)
        {
            if(!class_task_yumao_saved)
            {
                class_task_yumao_backup = yumao;       // 首次进入分类右绕时记录正常预瞄层：结束时和路障一样显式恢复，而不是只等下一帧默认覆盖
                class_task_yumao_saved = 1;
            }
            yumao = 13;                           // 分类右绕时把预瞄层收近到和路障一致：与左绕保持对称，只改预瞄距离不改现有结构
            xunxian_dir = 1;                      // 分类右绕锁定右侧控制方向：避免普通巡线侧覆盖任务绕行方向
            g_preview_source_mode = PREVIEW_SOURCE_RIGHT_EDGE; // 分类右绕恢复沿右边线取预瞄点：控制误差跟随绕行侧边线
        }
        else
        {
            g_preview_source_mode = PREVIEW_SOURCE_MID; // 分类直行保持中线：仍按正常循迹逻辑走中心
        }

        const int class_task_end_distance =
            (g_task_mode == TASK_MODE_LEFT || g_task_mode == TASK_MODE_RIGHT)
                ? (g_class_fixed_turn_out_distance + g_class_fixed_turn_back_distance)
                : CLASS_TASK_HOLD_TICKS; // 左/右沿边线绕行仍复用原两段里程总和作为保持距离，直行沿用原最短持续里程

        // 到达执行里程后结束本轮分类任务，等待下一次有效推理结果
        if(g_task_progress >= class_task_end_distance || chujie == 1)
        {
            const bool class_raoxing_finished =
                (g_task_mode == TASK_MODE_LEFT || g_task_mode == TASK_MODE_RIGHT); // 只在分类左/右绕行结束后启动路障判定冷却，分类直行不算绕行
            if(class_task_yumao_saved)
            {
                yumao = class_task_yumao_backup;       // 分类任务结束当帧立即恢复正常预瞄层：避免结束后同一帧后半段还继续沿用 13
                class_task_yumao_saved = 0;
            }
            g_task_mode = TASK_MODE_NONE;
            g_task_progress = 0;
            if(class_raoxing_finished)
            {
                g_luzhang_detect_block_after_raoxing_active = 1; // 分类绕行结束后禁止短距离内再判路障，避免分类红块/单边线形态触发路障
                g_luzhang_detect_block_after_raoxing_juli = 0;   // 冷却里程从分类绕行结束当帧重新开始累计
            }
            if(class_element_state_saved)
            {
                yuanhuan = class_yuanhuan_backup;             // 分类绕行结束后恢复进入绕行前的圆环状态，后续继续由圆环状态机正常出环
                dir_yuanhuan = class_dir_yuanhuan_backup;     // 恢复圆环方向，保证后续圆环巡线策略方向一致
                suo = class_suo_backup;                       // 恢复圆环状态2内部锁存，避免结束当帧策略突变
                juli = class_yuanhuan_juli_backup;            // 恢复圆环里程，避免分类绕行期间把圆环推进过头
                yuanhuan_pid = class_yuanhuan_pid_backup;     // 恢复圆环 PID 档标志
                xunji_pid = class_xunji_pid_backup;           // 恢复普通巡线 PID 档标志
                shizi = class_shizi_backup;                   // 恢复十字状态，后续继续由十字状态机正常退出
                len_shizi = class_len_shizi_backup;           // 恢复十字里程，避免分类绕行期间直接触发十字兜底退出
                class_element_state_saved = 0;
            }
        }
    }
    else if(class_task_yumao_saved && !class_prepare_allowed)
    {
        yumao = class_task_yumao_backup;               // 若分类任务已被其他高优先级元素抢占或提前清空，也要把 yumao 兜底恢复
        class_task_yumao_saved = 0;
    }

}

static float g_dynamic_speed_curve_filtered_px = 0.0f; // 动态控速曲率低通状态（单位：像素）：保存近远预瞄点横向差的滤波结果，仅服务速度决策
static uint8_t g_dynamic_speed_curve_filter_valid = 0; // 曲率低通状态有效标志：首帧或退出动态控速后重新用当前曲率初始化，避免沿用旧赛段数据
static float g_dynamic_speed_cmd_cache = 0.0f; // 动态控速斜坡输出缓存（单位：速度指令）：保存上一帧真正输出给 speed_act 的平滑速度
static uint8_t g_dynamic_speed_cmd_cache_valid = 0; // 动态控速斜坡缓存有效标志：停车、关闭或退出生效范围后重置，避免重新进入时突跳
static float g_dynamic_speed_last_error_px = 0.0f; // 姿态不稳判定上一帧误差（单位：像素）：用于计算图像误差单帧跳变量
static uint8_t g_dynamic_speed_last_error_valid = 0; // 上一帧误差有效标志：避免首次进入动态控速时把历史零值当成大跳变
static int g_dynamic_speed_unstable_hold_count = 0; // 姿态不稳禁提速剩余帧数（单位：图像帧）：大角速度或大误差跳变后延迟释放提速

static void reset_dynamic_speed_smooth_runtime(float speed_value)
{
    g_dynamic_speed_curve_filtered_px = 0.0f; // 退出动态控速时清掉曲率滤波值：下次重新进入时从当前画面重新初始化
    g_dynamic_speed_curve_filter_valid = 0;
    g_dynamic_speed_cmd_cache = speed_value; // 斜坡缓存同步到当前基础速度或停车速度：避免下次打开动态控速首帧突跳
    g_dynamic_speed_cmd_cache_valid = 0;
    g_dynamic_speed_last_error_px = (float)g_error_snapshot;
    g_dynamic_speed_last_error_valid = 0;
    g_dynamic_speed_unstable_hold_count = 0;
}

static float clamp_unit_float(float value)
{
    if(value < 0.0f)
    {
        return 0.0f; // 低通权重低于 0 时按 0 处理：等价于完全保持旧滤波值
    }
    if(value > 1.0f)
    {
        return 1.0f; // 低通权重大于 1 时按 1 处理：等价于完全使用当前帧新值
    }
    return value;
}

static float step_dynamic_speed_towards(float current_speed, float target_speed, bool forbid_speed_up)
{
    float target = target_speed;
    if(forbid_speed_up && target > current_speed)
    {
        target = current_speed; // 姿态不稳期间只允许压速或保持，不允许因图像瞬间变直而立刻提速
    }

    const float delta = target - current_speed;
    if(delta > 0.0f)
    {
        const float up_step = (g_dynamic_speed_ramp_up_step > 0.0f) ? g_dynamic_speed_ramp_up_step : delta; // 非正步长按直接跟随处理，避免参数异常导致速度卡死
        return current_speed + ((delta > up_step) ? up_step : delta);
    }
    if(delta < 0.0f)
    {
        const float down_step = (g_dynamic_speed_ramp_down_step > 0.0f) ? g_dynamic_speed_ramp_down_step : -delta; // 非正步长按直接跟随处理，保持异常配置下仍能降速
        const float abs_delta = -delta;
        return current_speed - ((abs_delta > down_step) ? down_step : abs_delta);
    }
    return current_speed;
}

static float calc_sq_speed_penalty(float signal_abs_px, float deadband_px, float gain)
{
    if(gain <= 0.0f)
    {
        return 0.0f; // 增益非正时直接关闭该项降速：便于后续单独屏蔽曲率项或误差项而不改主流程结构
    }

    const float extra_signal_px = signal_abs_px - deadband_px; // 超出死区的有效量（单位：像素）：只有这一段才参与平方降速
    if(extra_signal_px <= 0.0f)
    {
        return 0.0f; // 仍在死区内时该项不产生降速：避免直道轻微波动也持续压低基础速度
    }

    return gain * extra_signal_px * extra_signal_px; // 统一平方降速量：曲率前馈和误差兜底都复用这一种量纲
}

static bool is_short_preview_speed_slowdown_active()
{
    const int active_preview_idx = get_active_preview_index(); // 短线降速按当前真正使用的预瞄层判断，坡道状态不再沿用普通 yumao
    if(!g_short_preview_speed_slowdown_enable || active_preview_idx <= 0)
    {
        return false; // 开关关闭或预瞄层异常时不触发额外压速，避免影响正常基础速度链
    }

    if(g_preview_source_mode == PREVIEW_SOURCE_LEFT_EDGE)
    {
        return (Lnum2 > 0 && Lnum2 <= active_preview_idx); // 当前沿左边线取预瞄时，左边线到不了当前预瞄层才认为“取不到需要点”
    }
    if(g_preview_source_mode == PREVIEW_SOURCE_RIGHT_EDGE)
    {
        return (Rnum2 > 0 && Rnum2 <= active_preview_idx); // 当前沿右边线取预瞄时，右边线到不了当前预瞄层才触发短线降速
    }
    if(g_preview_source_mode != PREVIEW_SOURCE_MID)
    {
        return false; // 未知预瞄来源不额外压速，保持原控制链安全回退
    }

    if(xunxian_dir == -1)
    {
        return (Lnum2 > 0 && Lnum2 <= active_preview_idx) || (Lmidnum2 > 0 && Lmidnum2 <= active_preview_idx); // 左侧控制时沿用原逻辑：左边线或左中线任一短到够不着预瞄层就触发短线降速
    }
    if(xunxian_dir == 1)
    {
        return (Rnum2 > 0 && Rnum2 <= active_preview_idx) || (Rmidnum2 > 0 && Rmidnum2 <= active_preview_idx); // 右侧控制时沿用原逻辑：右边线或右中线任一短到够不着预瞄层就触发短线降速
    }

    return false; // 当前没有明确控制侧时不靠短线逻辑额外降速，避免把临时状态误判成短线弯
}

static bool is_curve_ff_speed_allowed_for_frame(bool zebra_should_stop)
{
    if(zebra_should_stop)
    {
        return false; // 斑马线停车优先级最高：停车帧不参与曲率前馈和误差兜底调速
    }
    if(luzhang != 0 || shizi != 0)
    {
        return false; // 路障与十字阶段沿用原基础速度链：避免单边线/重搜状态下曲率前馈误把状态切换当成大弯
    }
    if(g_task_mode != TASK_MODE_NONE)
    {
        return false; // 分类绕行阶段不启用这套调速：当前任务会切近预瞄和单边线，先避免和分类状态机互相干扰
    }
    return true; // 普通巡线与圆环阶段允许启用曲率前馈主调速：圆环本次不做额外拦截
}

static float calc_error_sq_dynamic_speed(float base_speed, bool zebra_should_stop)
{
    if(!g_error_sq_speed_enable)
    {
        reset_dynamic_speed_smooth_runtime(base_speed);
        return base_speed; // 总开关关闭时直接沿用原基础速度：保证默认行为与改动前一致
    }
    if(base_speed <= 0.0f)
    {
        reset_dynamic_speed_smooth_runtime(base_speed);
        return base_speed; // 当前基础速度本来就是停车或无效值时不再做动态降速：避免覆盖停车语义
    }
    if(!is_curve_ff_speed_allowed_for_frame(zebra_should_stop))
    {
        reset_dynamic_speed_smooth_runtime(base_speed);
        return base_speed; // 当前帧不在“普通巡线+圆环”允许范围内时直接回到原基础速度：保持元素状态机车感不变
    }

    float min_ratio = g_error_sq_speed_min_ratio; // 当前最低速度比例缓存：局部复制后再限幅，避免异常配置直接把基础速度夹反
    if(min_ratio < 0.0f)
    {
        min_ratio = 0.0f; // 最低速度比例下夹到 0：防止手改变量后算出负速度下限
    }
    else if(min_ratio > 1.0f)
    {
        min_ratio = 1.0f; // 最低速度比例上夹到 1：超过基础速度时等价于不允许降速
    }

    const int far_offset = (g_curve_ff_speed_far_offset > 0) ? g_curve_ff_speed_far_offset : 1; // 远点偏移至少为 1：保证曲率前馈比较的是两个不同预瞄层
    const int active_preview_idx = get_active_preview_index(); // 动态控速近点跟随当前控制实际预瞄层，坡道状态使用坡道专用预瞄点
    int preview_x_now = 0; // 当前控制实际使用的近点 x 坐标（像素）：对应当前 yumao 预瞄层
    int preview_y_now = 0; // 当前控制实际使用的近点 y 坐标（像素）：仅用于和远点保持同源取点，不单独参与降速公式
    int preview_x_far = 0; // 当前控制实际使用的远点 x 坐标（像素）：对应 yumao + far_offset 预瞄层
    int preview_y_far = 0; // 当前控制实际使用的远点 y 坐标（像素）：仅用于调试和保持取点接口一致
    float curve_penalty = 0.0f; // 曲率前馈降速量（单位：速度指令）：由近远两点横向差平方换算得到
    float curve_abs_px = 0.0f; // 当前参与调速的曲率幅值（单位：像素）：默认 0，取到近远点后再更新，用于曲率前馈降速
    if(get_tracking_preview_point_xy_by_index(active_preview_idx, &preview_x_now, &preview_y_now, true) &&
       get_tracking_preview_point_xy_by_index(active_preview_idx + far_offset, &preview_x_far, &preview_y_far, true))
    {
        const float curve_abs_raw_px = std::fabs((float)preview_x_far - (float)preview_x_now); // 当前帧控制线近远两点横向差绝对值（单位：像素）：姿态晃动时该值会单帧跳变
        curve_abs_px = curve_abs_raw_px;
        if(g_dynamic_speed_smooth_enable)
        {
            const float alpha = clamp_unit_float(g_dynamic_speed_curve_filter_alpha); // 低通新值权重：把姿态晃动造成的单帧曲率尖峰压掉
            if(!g_dynamic_speed_curve_filter_valid)
            {
                g_dynamic_speed_curve_filtered_px = curve_abs_raw_px; // 首帧直接用当前曲率初始化，避免从 0 慢慢爬导致入弯压速滞后
                g_dynamic_speed_curve_filter_valid = 1;
            }
            else
            {
                g_dynamic_speed_curve_filtered_px = g_dynamic_speed_curve_filtered_px * (1.0f - alpha) + curve_abs_raw_px * alpha;
            }
            curve_abs_px = g_dynamic_speed_curve_filtered_px;
        }
        curve_penalty = calc_sq_speed_penalty(curve_abs_px, g_curve_ff_speed_deadband_px, g_curve_ff_speed_gain); // 曲率前馈主项：提前看到弯再先降一点基础速度
    }
    else
    {
        g_dynamic_speed_curve_filter_valid = 0; // 当前帧取不到近远点时不沿用旧曲率，避免丢线或切状态后继续误压速
    }

    const float error_abs_px = std::fabs((float)g_error_snapshot); // 当前控制实际使用的横向误差绝对值（单位：像素）：继续保留给“已经偏大”时的兜底降速
    const float error_penalty = calc_sq_speed_penalty(error_abs_px, g_error_sq_speed_deadband_px, g_error_sq_speed_gain); // 误差平方兜底项：曲率前馈没提前压住时再补一段降速
    const float min_speed = base_speed * min_ratio; // 本次允许的最低基础速度（单位：编码器计数/控制周期）：全部主流程统一按当前基础速度比例下夹
    float dynamic_speed = base_speed - curve_penalty - error_penalty; // 统一动态基础速度：先按前方弯曲趋势前馈降速，再叠加当前误差兜底降速
    if(is_short_preview_speed_slowdown_active())
    {
        dynamic_speed *= clamp_unit_float(g_short_preview_speed_slowdown_ratio); // 短线导致预瞄层取不到时，在正常动态降速结果上再乘独立系数；后续仍受最低速度比例保护
    }
    if(dynamic_speed < min_speed)
    {
        dynamic_speed = min_speed; // 下夹到最低速度比例：防止曲率项与误差项叠加后掉速过猛影响普通弯道和圆环连续性
    }
    else if(dynamic_speed > base_speed)
    {
        dynamic_speed = base_speed; // 上夹到当前基础速度：保证该逻辑只负责减速，不会反向把速度抬高
    }

    if(!g_dynamic_speed_smooth_enable)
    {
        g_dynamic_speed_cmd_cache = dynamic_speed; // 平滑关闭时同步缓存到原始动态速度：下次打开时不会从旧速度跳变
        g_dynamic_speed_cmd_cache_valid = 1;
        g_dynamic_speed_last_error_px = (float)g_error_snapshot;
        g_dynamic_speed_last_error_valid = 1;
        g_dynamic_speed_unstable_hold_count = 0;
        return dynamic_speed;
    }

    const float error_now_px = (float)g_error_snapshot; // 当前图像误差快照（单位：像素）：用于判断姿态晃动导致的误差单帧突变
    float error_delta_px = 0.0f;
    if(g_dynamic_speed_last_error_valid)
    {
        error_delta_px = std::fabs(error_now_px - g_dynamic_speed_last_error_px);
    }
    g_dynamic_speed_last_error_px = error_now_px;
    g_dynamic_speed_last_error_valid = 1;

    const bool gyro_unstable = (g_dynamic_speed_unstable_gyro_abs > 0.0f) &&
                               (std::fabs((float)g_gyro_z_snapshot) >= g_dynamic_speed_unstable_gyro_abs); // 大角速度时认为车身仍在剧烈转动，暂时不允许提速
    const bool error_unstable = (g_dynamic_speed_unstable_error_delta_px > 0.0f) &&
                                (error_delta_px >= g_dynamic_speed_unstable_error_delta_px); // 图像误差单帧跳变过大时，多数来自姿态晃动或预瞄点跳动
    if(gyro_unstable || error_unstable)
    {
        g_dynamic_speed_unstable_hold_count = (g_dynamic_speed_unstable_hold_frames > 0) ? g_dynamic_speed_unstable_hold_frames : 0;
    }
    else if(g_dynamic_speed_unstable_hold_count > 0)
    {
        g_dynamic_speed_unstable_hold_count--;
    }

    if(!g_dynamic_speed_cmd_cache_valid)
    {
        g_dynamic_speed_cmd_cache = dynamic_speed; // 首次进入动态控速直接对齐当前目标：避免从 0 或旧速度慢慢爬
        g_dynamic_speed_cmd_cache_valid = 1;
        return dynamic_speed;
    }

    const bool forbid_speed_up = (g_dynamic_speed_unstable_hold_count > 0); // 姿态不稳期间只允许降速/保持，避免画面/车身晃动时速度来回抽动
    float smoothed_speed = step_dynamic_speed_towards(g_dynamic_speed_cmd_cache, dynamic_speed, forbid_speed_up);
    if(smoothed_speed < min_speed)
    {
        smoothed_speed = min_speed; // 斜坡后再次限幅：保证动态速度不会低于配置的最低比例
    }
    else if(smoothed_speed > base_speed)
    {
        smoothed_speed = base_speed; // 斜坡后再次限幅：保证动态控速不会反向抬高基础速度
    }
    g_dynamic_speed_cmd_cache = smoothed_speed;
    return smoothed_speed;
}

//速度决策
void speed_juece()
{
    if(g_red_trigger_pid_brake_active)
    {
        speed_act=0;      // 红块刹停调试：图像线程持续给速度环 0 目标，程序继续跑图像/推理但车辆不再恢复速度
        fuya_dutyL1=500;  // 红块刹停时负压/电调保持停车值，避免停车后负压继续工作
        fuya_dutyR1=500;  // 右侧停车值同步维护，保持状态变量一致
        return;
    }
    const bool zebra_should_stop = ((banmacishu % 2) == 1); // 斑马线奇偶控制：奇数停车、偶数运行；用于起跑/终点跨线控制
    if(chujie == 1 || zebra_should_stop)
    { 
        speed_act=0;    // 出界或斑马线停车时清零目标速度：恢复正常安全停车逻辑
        fuya_dutyL1=500;  // 停车时左负压占空比清零：避免电机停了但负压还在工作
        fuya_dutyR1=500;  // 停车时右负压占空比清零：与左侧保持一致
    }
    else if(luzhang == 1)
    {
        speed_act = g_luzhang_fixed_speed; // 路障绕行使用单独固定速度：避免动态速度被路障状态旁路后直接恢复普通高速
        fuya_dutyL1=fuya_dutyL;
        fuya_dutyR1=fuya_dutyR;
    }
    else if((g_task_mode == TASK_MODE_LEFT || g_task_mode == TASK_MODE_RIGHT) &&
            luzhang == 0 && podao == PODAO_NONE)
    {
        speed_act = g_luzhang_fixed_speed; // 分类左/右绕行真正接管控制时复用路障固定速度；圆环/十字内分类绕行也走同一速度
        fuya_dutyL1=fuya_dutyL;
        fuya_dutyR1=fuya_dutyR;
    }
    else if(shizi == 1)
    {
        speed_act = g_shizi_fixed_speed; // 十字状态使用单独固定速度：不叠加普通动态降速，保证十字内速度稳定且调参入口集中
        fuya_dutyL1=fuya_dutyL;
        fuya_dutyR1=fuya_dutyR;
    }
    else if(podao != PODAO_NONE)
    {
        speed_act = g_podao_fixed_speed; // 坡道状态使用单独固定速度：避免坡面线形变形时动态控速误降/误升，三段坡道状态统一车速
        fuya_dutyL1=fuya_dutyL;
        fuya_dutyR1=fuya_dutyR;
    }
    else if(white_jiansu_flag && !(g_red_slowdown_active && yuanhuan == 0 && luzhang == 0 && shizi == 0 && podao == PODAO_NONE))
    {
        speed_act = jiansu_sudu;
        fuya_dutyL1=fuya_dutyL;
        fuya_dutyR1=fuya_dutyR;
        return;
    }
    else
    {
        // 通过第一条斑马线后进入正式跑车阶段：默认给当前基础巡航速度，若打开动态速度则在这里按曲率前馈主项+误差平方兜底统一修正。
        const float base_speed = curve_pid_select_base_speed(aver_Speed,
                                                             aver_Speed_curve,
                                                             g_curve_diff_active_snapshot);
        speed_act = calc_error_sq_dynamic_speed(base_speed, zebra_should_stop);
        if(g_red_slowdown_active && yuanhuan == 0 && luzhang == 0 && shizi == 0 && podao == PODAO_NONE)
        {
            float slowdown_scale = g_red_slowdown_speed_scale; // 本帧实际使用的红块减速系数：局部限幅，防止调参写出 0~1 范围
            if(slowdown_scale < 0.0f)
            {
                slowdown_scale = 0.0f;
            }
            else if(slowdown_scale > 1.0f)
            {
                slowdown_scale = 1.0f;
            }
#if RED_SLOWDOWN_PRINT_ENABLE
            const float speed_before_red_slowdown = speed_act; // 红块提前减速前速度（单位：速度目标）：仅在打开打印时用于显示本帧实际从多少降到多少
#endif
            speed_act *= slowdown_scale; // 红块超过提前减速阈值时只压低目标速度，不改红块 ROI/推理/绕行状态机
#if RED_SLOWDOWN_PRINT_ENABLE
            static int red_slowdown_speed_print_tick = 0; // 红块减速速度打印节流计数：避免减速持续期间每帧刷屏
            if((++red_slowdown_speed_print_tick % 10) == 1)
            {
                printf("红块开始减速：速度 %.1f -> %.1f，减速系数 %.2f\n",
                       speed_before_red_slowdown,
                       speed_act,
                       slowdown_scale);
                fflush(stdout);
            }
#endif
        }
        fuya_dutyL1=fuya_dutyL;
        fuya_dutyR1=fuya_dutyR;
    }
}

#if TRACK_ARRAY_DEBUG
// 低频打印边线/中线数组内容，便于定位“有点但不成线”或“数组为空”问题
static void debug_print_points_array(const char* name, const float pts[][2], int num, int max_print)
{
    if(!name || !pts)
    {
        return;
    }
    if(max_print <= 0)
    {
        max_print = 1;
    }
    int show_n = num;
    if(show_n > max_print)
    {
        show_n = max_print;
    }
    // printf("[track_dbg] %s num=%d show=%d\n", name, num, show_n);
    for(int i = 0; i < show_n; i++)
    {
        // printf("[track_dbg] %s[%02d]=(%.1f, %.1f)\n", name, i, pts[i][0], pts[i][1]);
    }
}
#endif

// 按“点序列”绘制折线，直接使用你算法算出的边线点，避免上位机边线缓存对显示造成干扰
[[maybe_unused]] static void draw_polyline_from_points(const float pts[][2], int num, cv::Mat& img, const cv::Scalar& color, int thickness)
{
    if(num <= 0)
    {
        return;
    }

    const float scale_x = (LCDW > 0) ? ((float)img.cols / (float)LCDW) : 1.0f; // X 方向缩放系数：把 160 列坐标映射到当前图传图像宽度
    const float scale_y = (LCDH > 0) ? ((float)img.rows / (float)LCDH) : 1.0f; // Y 方向缩放系数：把 120 行坐标映射到当前图传图像高度

    // 上一个有效点坐标（用于连线）
    int prev_x = -1;
    // 上一个有效点坐标（用于连线）
    int prev_y = -1;
    for(int i = 0; i < num; i++)
    {
        const int raw_x = (int)(pts[i][0] + 0.5f); // 当前点 x（原始 160x120 坐标）
        const int raw_y = (int)(pts[i][1] + 0.5f); // 当前点 y（原始 160x120 坐标）
        if(raw_x < 0 || raw_x >= LCDW || raw_y < 0 || raw_y >= LCDH)
        {
            continue;
        }
        const int x = clip((int)(raw_x * scale_x + 0.5f), 0, img.cols - 1); // 显示用 x：按当前图传图像宽度自适应映射
        const int y = clip((int)(raw_y * scale_y + 0.5f), 0, img.rows - 1); // 显示用 y：按当前图传图像高度自适应映射

        cv::circle(img, cv::Point(x, y), 1, color, -1); // 当前点可视化
        if(prev_x >= 0 && prev_y >= 0)
        {
            cv::line(img, cv::Point(prev_x, prev_y), cv::Point(x, y), color, thickness); // 与上一点连线
        }
        prev_x = x;
        prev_y = y;
    }
}

// 在彩色图传图像上画当前实际参与控制的预瞄点，便于观察纯跟踪误差取点位置
[[maybe_unused]] static void draw_active_preview_point(cv::Mat& img)
{
    int preview_x = -1; // 预瞄点 x 坐标（像素）
    int preview_y = -1; // 预瞄点 y 坐标（像素）
    if(!get_active_preview_point_xy(&preview_x, &preview_y, true))
    {
        return;
    }

    const float scale_x = (LCDW > 0) ? ((float)img.cols / (float)LCDW) : 1.0f;   // 预瞄点 X 缩放系数：把控制坐标映射到当前图传图像宽度
    const float scale_y = (LCDH > 0) ? ((float)img.rows / (float)LCDH) : 1.0f;   // 预瞄点 Y 缩放系数：把控制坐标映射到当前图传图像高度
    const int draw_x = clip((int)(preview_x * scale_x + 0.5f), 0, img.cols - 1); // 显示用预瞄点 x：按当前彩图传宽度映射
    const int draw_y = clip((int)(preview_y * scale_y + 0.5f), 0, img.rows - 1); // 显示用预瞄点 y：按当前彩图传高度映射
    const int outer_radius = (img.cols >= 320) ? 5 : 3;                           // 外圈半径：按图像尺寸自适应，160 图传下避免遮住边线细节

    cv::circle(img, cv::Point(draw_x, draw_y), outer_radius, cv::Scalar(255, 0, 255), 1); // 预瞄点：洋红色空心圈，不再叠加黑色内圈
}

[[maybe_unused]] static void draw_red_roi_box_color(cv::Mat& img)
{
    if(!g_red_roi_preview_active || g_red_roi_box_w <= 0 || g_red_roi_box_h <= 0)
    {
        return;
    }
    const float scale_x = (CAMERA_FRAME_W > 0) ? ((float)img.cols / (float)CAMERA_FRAME_W) : 1.0f;   // ROI 框 X 缩放系数：当前记录为 320 原图坐标
    const float scale_y = (CAMERA_FRAME_H > 0) ? ((float)img.rows / (float)CAMERA_FRAME_H) : 1.0f;   // ROI 框 Y 缩放系数：当前记录为 320 原图坐标
    if(g_red_upper_edge_active)
    {
        const cv::Point upper_left(
            clip((int)(g_red_upper_edge_x[0] * scale_x + 0.5f), 0, img.cols - 1),
            clip((int)(g_red_upper_edge_y[0] * scale_y + 0.5f), 0, img.rows - 1));
        const cv::Point upper_right(
            clip((int)(g_red_upper_edge_x[1] * scale_x + 0.5f), 0, img.cols - 1),
            clip((int)(g_red_upper_edge_y[1] * scale_y + 0.5f), 0, img.rows - 1));
        cv::line(img, upper_left, upper_right, cv::Scalar(0, 255, 255), 1); // 黄色红块上沿线：显示法线裁剪框的依据边
    }
    cv::Point pts[4];
    for(int i = 0; i < 4; i++)
    {
        pts[i] = cv::Point(
            clip((int)(g_red_roi_quad_x[i] * scale_x + 0.5f), 0, img.cols - 1),
            clip((int)(g_red_roi_quad_y[i] * scale_y + 0.5f), 0, img.rows - 1));
    }
    for(int i = 0; i < 4; i++)
    {
        cv::line(img, pts[i], pts[(i + 1) & 3], cv::Scalar(0, 0, 255), 1); // 红色 ROI 四边形：显示真实分类裁剪范围，不再显示外接矩形
    }
    if(g_red_lower_edge_active)
    {
        const cv::Point lower_left(
            clip((int)(g_red_lower_edge_x[0] * scale_x + 0.5f), 0, img.cols - 1),
            clip((int)(g_red_lower_edge_y[0] * scale_y + 0.5f), 0, img.rows - 1));
        const cv::Point lower_right(
            clip((int)(g_red_lower_edge_x[1] * scale_x + 0.5f), 0, img.cols - 1),
            clip((int)(g_red_lower_edge_y[1] * scale_y + 0.5f), 0, img.rows - 1));
        cv::line(img, lower_left, lower_right, cv::Scalar(255, 0, 0), 1); // 蓝色原始红块下沿线：显示最初白黑跳变定位到的红块下边
    }
}

static void draw_track_overlay_color(cv::Mat& img, float scale_x, float scale_y)
{
    for(int i = 0; i < Lnum2; i++)
    {
        const int x = clip((int)(L_out[i][0] * scale_x + 0.5f), 0, img.cols - 1);
        const int y = clip((int)(L_out[i][1] * scale_y + 0.5f), 0, img.rows - 1);
        cv::circle(img, cv::Point(x, y), 1, cv::Scalar(255, 0, 0), -1); // 左边线：蓝色
    }
    for(int i = 0; i < Rnum2; i++)
    {
        const int x = clip((int)(R_out[i][0] * scale_x + 0.5f), 0, img.cols - 1);
        const int y = clip((int)(R_out[i][1] * scale_y + 0.5f), 0, img.rows - 1);
        cv::circle(img, cv::Point(x, y), 1, cv::Scalar(0, 255, 0), -1); // 右边线：绿色
    }
    for(int i = 0; i < Lmidnum2 && xunxian_dir == -1; i++)
    {
        const int x = clip((int)(Lout_MID[i][0] * scale_x + 0.5f), 0, img.cols - 1);
        const int y = clip((int)(Lout_MID[i][1] * scale_y + 0.5f), 0, img.rows - 1);
        cv::circle(img, cv::Point(x, y), 1, cv::Scalar(0, 255, 255), -1); // 当前控制中线：黄色
    }
    for(int i = 0; i < Rmidnum2 && xunxian_dir == 1; i++)
    {
        const int x = clip((int)(Rout_MID[i][0] * scale_x + 0.5f), 0, img.cols - 1);
        const int y = clip((int)(Rout_MID[i][1] * scale_y + 0.5f), 0, img.rows - 1);
        cv::circle(img, cv::Point(x, y), 1, cv::Scalar(0, 255, 255), -1); // 当前控制中线：黄色
    }
}

// 生成 160x120 彩色图传调试图：使用缩放后的彩图 frame2，再叠加彩色边线/中线/预瞄点。
void build_debug_tx_frame_track_color()
{
    if(frame2.empty())
    {
        debug_tx_color_frame.release();
        return;
    }
    frame2.copyTo(debug_tx_color_frame);
    draw_track_overlay_color(debug_tx_color_frame, 1.0f, 1.0f);
    draw_active_preview_point(debug_tx_color_frame);
}

// 生成 320x240 彩色图传调试图：底图直接使用摄像头原始彩图，只叠加识别 ROI 框。
void build_debug_tx_frame_color()
{
    if(frame.empty())
    {
        debug_tx_color_frame.release();
        return;
    }
    frame.copyTo(debug_tx_color_frame);       // 彩色图传直接使用 320x240 原始帧
    draw_red_roi_box_color(debug_tx_color_frame); // 彩色图默认画识别 ROI 框，方便直接看识别区域
}

// 生成上位机图传调试图：底图为 160x120 二值化结果，叠加边线/中线点。
void build_debug_tx_frame_binary()
{
    if(compressed.empty())
    {
        debug_tx_frame.release();
        return;
    }
    compressed.copyTo(debug_tx_frame);          // 默认灰度/二值图传直接使用当前二值化图像，不再叠加边线/中线

    // 叠加左右边界点（灰度 0，黑色，和白底二值图对比最强）
    for(int i = 0; i < Lnum2; i++)
    {
        int x = (int)L_out[i][0];
        int y = (int)L_out[i][1];
        if(x >= 0 && x < LCDW && y >= 0 && y < LCDH)
        {
            cv::circle(debug_tx_frame, cv::Point(x, y), 1, cv::Scalar(0), -1);
        }
    }
    for(int i = 0; i < Rnum2; i++)
    {
        int x = (int)R_out[i][0];
        int y = (int)R_out[i][1];
        if(x >= 0 && x < LCDW && y >= 0 && y < LCDH)
        {
            cv::circle(debug_tx_frame, cv::Point(x, y), 1, cv::Scalar(0), -1);
        }
    }

    // 叠加当前实际参与控制的中线点（灰度 128，避免另一条坏中线干扰）
    for(int i = 0; i < Lmidnum2 && xunxian_dir == -1; i++)
    {
        int x = (int)Lout_MID[i][0];
        int y = (int)Lout_MID[i][1];
        if(x >= 0 && x < LCDW && y >= 0 && y < LCDH)
        {
            cv::circle(debug_tx_frame, cv::Point(x, y), 1, cv::Scalar(128), -1);
        }
    }
    for(int i = 0; i < Rmidnum2 && xunxian_dir == 1; i++)
    {
        int x = (int)Rout_MID[i][0];
        int y = (int)Rout_MID[i][1];
        if(x >= 0 && x < LCDW && y >= 0 && y < LCDH)
        {
            cv::circle(debug_tx_frame, cv::Point(x, y), 1, cv::Scalar(128), -1);
        }
    }

    // 标记预瞄点位置（白色空心圈，半径加大，便于观察误差计算点）
    int preview_x = -1; // 当前控制实际使用的预瞄点 x（像素）
    int preview_y = -1; // 当前控制实际使用的预瞄点 y（像素）
    if(get_active_preview_point_xy(&preview_x, &preview_y, true))
    {
        cv::circle(debug_tx_frame, cv::Point(preview_x, preview_y), 3, cv::Scalar(255), 1);
    }
}

void stop_test()
{
    if(is_assistant_control_tune_mode())
    {
        chujie = 0; // 控制环单独联调模式下强制清空出界标志：避免残留 chujie 继续干扰角速度/速度环联调
        current_out_of_track = false; // 联调模式不再统计当前帧是否出界：此时主要验证控制环本体，不让图像链路打断电机输出
        out_of_track = false; // 联调模式下同步清空最终出界判定：避免后续其他逻辑继续消费旧出界状态
        out_of_track_counter = 0; // 联调模式下重置出界计数器：退出联调回到正常跑车时重新从 0 开始统计
        return;
    }

    if(podao != PODAO_NONE)
    {
        clear_outtrack_state_for_protect_state(); // 坡道相关状态内禁止出界停车：坡面会让逆透视和线长短暂不稳定
        return;
    }

    if(g_class_prepare_active != 0 || g_task_mode != TASK_MODE_NONE)
    {
        clear_outtrack_state_for_protect_state(); // 分类准备/绕行阶段禁止出界停车：绕行会主动切短预瞄或延单边线，不能用普通双中线丢失判出界
        return;
    }

    // 注意：这里要用“十字状态变量 shizi”，不是函数 if_shizi()
    if(chujie==0 && luzhang==0 && ifzhi_R==0 && yuanhuan==0 && ifzhi_L==0 && shizi==0)
    {
        if(Lmidnum2<3 && Rmidnum2<3)
        {
            current_out_of_track = true;
        }
        else
        {
           current_out_of_track = false; 
        }

        if (current_out_of_track == true)
        {
            out_of_track_counter++;
            if(out_of_track_counter >= OUT_OF_TRACK_THRESHOLD)
                {
                     out_of_track = true;
                }
        }
        else 
        {
            out_of_track_counter = 0;
            out_of_track = false;
        }

        if(out_of_track == true)
        {
            chujie=1;
            // std::cerr << "警告：车辆已出界！采取紧急停止措施" << std::endl;
            return;
        }
    }
}

void if_beep()
{
    const bool round_state2_beep = (yuanhuan == 2); // 圆环 2 状态持续蜂鸣：只要还在状态 2 就响，离开状态 2 后不再由圆环维持蜂鸣
#if BEEP_ELEMENT_PRINT_ENABLE
    static bool last_round_state2_beep = false;     // 上一帧是否处于圆环 2 持续蜂鸣状态：用于只在状态边沿打印中文提示
    if(round_state2_beep && !last_round_state2_beep)
    {
        printf("蜂鸣器响：判断到圆环2状态\n"); // 圆环2是持续蜂鸣，不走 trigger_beep_event，这里只在进入圆环2时打印一次
        fflush(stdout);                       // 立即刷新终端输出，方便板端实车确认圆环2触发时刻
    }
    last_round_state2_beep = round_state2_beep;
#endif

    if(g_beep_hold_frames > 0)
    {
        beep_flag = 1;          // 保持期内持续拉高蜂鸣器标志：元素报警可以稳定持续若干帧
        g_beep_hold_frames--;   // 每处理一帧递减一次：图像主流程结束后自动接近关闭
    }
    else
    {
        beep_flag = 0;          // 保持时间耗尽后自动关闭蜂鸣器，避免元素状态维持期间一直鸣叫
    }

    if(beep_flag == 1 || round_state2_beep)
    {
        beep.set_level(1);      // 蜂鸣器高电平输出：事件保持期或圆环 2 状态任一成立就响
    }
    else
    {
        beep.set_level(0);      // 蜂鸣器低电平关闭
    }
}

void ImageProcess(PIDController& pid)
{
   // printf("2");
    // 读取按键并更新启动状态机（tuxiang_start / fuya_start）
    key_set();
    image_process();
    if(podao == PODAO_NONE)
    {
        if_banmaxian(); // 坡道状态禁止判断斑马线：坡道只保留状态机、速度和误差清零，不让其他元素抢状态
    }
    if_podao();
    search_bianxian();
    //if_qipao();
    if(podao == PODAO_NONE)
    {
        if_shizi(); 
        if_yuanhuan();
    }
    apply_track_pid_profile(select_track_pid_profile_for_frame()); // 每帧按当前元素状态切到普通巡线/圆环参数档：新角速度环参数也一并跟随切换
    if(podao == PODAO_NONE)
    {
        if_luzhang(); // 坡道状态禁止判断路障：坡道只保留状态机、速度和误差清零，不让路障抢状态
    }
    //find_longest_white_column(); // 最长白列减速兜底：元素状态更新后再判定，避免在圆环/路障/十字/坡道中提前攒 flag
    //longest_white_column_jiansu(); // 最长白列减速里程推进：每帧累计降速保持和冷却里程，防止 flag 卡住
    if_beep();
    if(!build_podao_mid_from_edges())
    {
        get_mid_L(L_out, Lnum2, Lin_MID, &Lmidnum, 2);
        get_mid_R(R_out, Rnum2, Rin_MID, &Rmidnum, 2);
        Lmidnum2 = 50;
        Rmidnum2 = 50;
        resample_points(Rin_MID, Rmidnum, Rout_MID, &Rmidnum2, 3);
        resample_points(Lin_MID, Lmidnum, Lout_MID, &Lmidnum2, 3);//中线
    }
    debug_print_podao_state(); // 只打印坡道调试信息：TOF、坡道状态、里程、非逆透视标志和边线/中线点数

#if TRACK_ARRAY_DEBUG
    // 边线数组低频打印：用来核对 L_out/R_out 是否有连续有效点
    static int track_dbg_tick = 0;
    if((++track_dbg_tick % TRACK_ARRAY_DEBUG_INTERVAL) == 0)
    {
        debug_print_points_array("L_out", L_out, Lnum2, TRACK_ARRAY_DEBUG_MAX_POINTS);
        debug_print_points_array("R_out", R_out, Rnum2, TRACK_ARRAY_DEBUG_MAX_POINTS);
        debug_print_points_array("Lout_MID", Lout_MID, Lmidnum2, TRACK_ARRAY_DEBUG_MAX_POINTS);
        debug_print_points_array("Rout_MID", Rout_MID, Rmidnum2, TRACK_ARRAY_DEBUG_MAX_POINTS);
    }
#endif

#if !CLASSIFY_INFER_ENABLE
    reset_classification_runtime_state(); // 临时关闭推理时，每帧先清掉分类链状态，保证 xunxian_celue() 只走普通循迹/元素逻辑
#else
    static uint32_t red_detect_divider = 0; // 红块检测分频计数器：红块只服务于分类触发，不需要每帧都全图扫描
    if(podao == PODAO_NONE && (++red_detect_divider % RED_DETECT_EVERY_N) == 0)
    {
        update_red_roi_cache_and_preview(); // 提前在策略计算前更新红块 ROI/准备态，减少分类绕行控制点滞后一整帧
    }
    else if(podao != PODAO_NONE)
    {
        reset_classification_runtime_state(); // 坡道状态禁止分类元素：清掉红块 ROI/准备态/任务标志，避免出坡道后沿用坡道期间的旧红块
    }
#endif
    xunxian_celue();
    debug_print_element_state(); // 低频打印元素判定最终状态，便于定位“圆环被误判成路障”这类状态机冲突
    //std::cout << "xunxian_dir:" << xunxian_dir << std::endl;
    pid.get_error();
    update_segmented_direction_pid_blend(); // 分段方向 PID：中线、策略和误差都更新后再计算曲率 blend，供 8ms 外环读取
    stop_test();
    speed_juece();
#if ASSISTANT_TCP_IMAGE_ENABLE
    if(seekfree_assistant_tcp_debug::ready())
    {
        // 图传调试图只在上位机已经连上时才构建，避免未连接时白白做 resize/画框等额外开销
#if ASSISTANT_TX_COLOR_ENABLE
        build_debug_tx_frame_color(); // 320x240 原彩图默认只画红色识别框
        debug_tx_frame.release();     // 当前发彩图，灰度调试图这一帧直接释放，减少无用构图
#else
        build_debug_tx_frame_track_color(); // 160x120 缩放彩图，默认画彩色边线/中线/预瞄点
        debug_tx_frame.release();           // 当前发 RGB565 彩色二值调试图，灰度缓存不再构建
#endif
        frame_ready = 1;             // 只有真正准备好了本次要发的图像后才通知回调发送
    }
    else
    {
        debug_tx_color_frame.release(); // 上位机未连接时不保留旧调试图，避免后续误发上一帧缓存
        debug_tx_frame.release();       // 上位机未连接时不构建灰度调试图，优先保证循迹与控制主链
        frame_ready = 0;
    }
#else
    debug_tx_color_frame.release();     // 总开关关闭时明确释放图传缓存：减少主循环里无意义的内存占用
    debug_tx_frame.release();
    frame_ready = 0;
#endif
}

void clean_frame()
{
     motor_pwm_1.set_duty(0);
     motor_pwm_2.set_duty(0);
     esc_pwm_1.set_duty(500);
     esc_pwm_2.set_duty(500);
     speed_act=0;

}

void perform_runtime_shutdown()
{
    if(g_runtime_shutdown_done)
    {
        return;
    }

    g_runtime_shutdown_requested = 1; // 先全局置退出请求：让 2ms/8ms 回调下一拍开始只走安全快返，不再继续正常控制
    g_runtime_shutdown_done = 1;      // 停机收尾只允许执行一次：避免重复 stop PIT 或重复释放摄像头带来额外边界问题

    clean_frame();                    // 收到 stop 后先立刻清零 PWM/速度目标：哪怕主循环还没完全退出来，也先把电机输出压到安全态
    pit_timer_inner.stop();           // 停 2ms 电机内环：避免速度环继续刷新 PWM
    pit_timer_direction.stop();       // 停 8ms 方向外环：避免继续产生目标角速度或继续图传
    clean_frame();                    // PIT 线程真正退出后再确认一次输出清零：防止 stop 尾拍残留最后一拍占空比

    reset_classification_runtime_state(); // 分类/红块运行态一并复位：后续手动重启 project 时从干净状态重新开始
    g_yaw_rate_target_snapshot = 0.0f;    // 目标角速度快照清零：避免终端或波形在退出前残留旧值
    g_yaw_rate_target_raw_snapshot = 0.0f; // 平滑前目标同步清零：保持示波器和控制状态一致
    g_gyro_z_snapshot = 0.0f;             // 角速度采样快照清零：便于和真正停车态一致
    frame_ready = 0;                      // 图传帧就绪标志清零：退出时不再尝试发送旧缓存

    if(g_lq_camera)
    {
        if(g_lq_camera->is_cam_opened())
        {
            g_lq_camera->stop_collect(); // 灵眼 Pro 摄像头主动停止采集：避免 stop 后设备句柄等到全局析构才释放
        }
        g_lq_camera.reset(); // 立即析构摄像头封装，确保设备句柄随停机流程释放
    }

    frame.release();                // 原图缓存释放：退出时回收图像主链占用
    frame2.release();               // 缩放图缓存释放：退出时回收图像主链占用
    gray_frame_full.release();       // 原图灰度缓存释放：退出时回收 320x240 灰度缓存
    gray_frame.release();           // 灰度图缓存释放：退出时回收图像主链占用
    compressed.release();           // 二值图/压缩图缓存释放：退出时回收图像主链占用
    debug_tx_frame.release();       // 灰度图传缓存释放：退出时不保留旧调试帧
    debug_tx_color_frame.release(); // 彩色图传缓存释放：退出时不保留旧调试帧
}

struct RedEdgeScanConfig
{
    int scan_start_y;           // 红块扫描起始行
    int scan_x_min;             // 红块扫描最小列
    int scan_x_max;             // 红块扫描最大列
    int scan_y_step;            // 纵向扫描步长
    int scan_x_step;            // 横向扫描步长
    int black_run_min;          // 白黑跳变后连续黑点确认长度
    int first_point_scan_down;  // 第一个有效点后后续列起扫下移量
    int slowdown_y_min;         // 减速触发最小纵坐标
    int trigger_y_min;          // 识别触发最小纵坐标
    float track_scale_x;        // 当前扫描坐标到 160x120 循迹坐标的 x 缩放
    float track_scale_y;        // 当前扫描坐标到 160x120 循迹坐标的 y 缩放
};

static RedEdgeScanConfig make_red_edge_scan_config_160()
{
    return {
        RED_EDGE_SCAN_START_Y,
        RED_EDGE_SCAN_X_MIN,
        RED_EDGE_SCAN_X_MAX,
        (RED_EDGE_SCAN_Y_STEP > 1) ? RED_EDGE_SCAN_Y_STEP : 1,
        1,
        (RED_EDGE_BLACK_RUN_MIN > 1) ? RED_EDGE_BLACK_RUN_MIN : 1,
        (RED_EDGE_FIRST_POINT_SCAN_DOWN > 0) ? RED_EDGE_FIRST_POINT_SCAN_DOWN : 0,
        RED_EDGE_SLOWDOWN_Y_MIN,
        RED_EDGE_TRIGGER_Y_MIN,
        1.0f,
        1.0f
    };
}

static bool is_pure_red_pixel_bgr(const cv::Vec3b& pixel)
{
    const int b = pixel[0]; // 当前像素 B 通道值（0~255）：OpenCV 默认 BGR 排列
    const int g = pixel[1]; // 当前像素 G 通道值（0~255）：用于排除偏黄/偏白区域
    const int r = pixel[2]; // 当前像素 R 通道值（0~255）：红块必须达到该通道下限
    return is_red_pixel_basic_bgr(b, g, r, RED_PURE_R_MIN, RED_PURE_G_MAX, RED_PURE_B_MAX);
}

static bool is_red_near_binary_edge(const cv::Mat& src_bgr, int edge_x, int edge_y)
{
    if(src_bgr.empty())
    {
        return false;
    }

    if(edge_x < 0 || edge_x >= src_bgr.cols || edge_y < 2 || edge_y >= src_bgr.rows)
    {
        return false; // 只检查“白-黑-黑”里的两个黑点，边界不足时不做越界访问
    }

    const cv::Vec3b* black_row_1 = src_bgr.ptr<cv::Vec3b>(edge_y - 1); // 第一个黑点原图行（单位：像素行）：对应二值白黑跳变后的第一行黑点
    const cv::Vec3b* black_row_2 = src_bgr.ptr<cv::Vec3b>(edge_y - 2); // 第二个黑点原图行（单位：像素行）：用于确认连续黑点确实来自红块
    return is_pure_red_pixel_bgr(black_row_1[edge_x]) ||
           is_pure_red_pixel_bgr(black_row_2[edge_x]); // 两个黑点任意一个为纯红就算有效红块边界，减少边缘错位导致的漏检
}

static int find_red_upper_edge_y_in_column(const cv::Mat& src_bgr, int edge_x, int red_start_y)
{
    if(src_bgr.empty())
    {
        return -1;
    }
    if(edge_x < 0 || edge_x >= src_bgr.cols)
    {
        return -1;
    }

    const int start_y = clip(red_start_y, 0, src_bgr.rows - 1);
    bool seen_red = false;
    int top_red_y = -1;
    for(int y = start_y; y >= 0; --y)
    {
        if(is_pure_red_pixel_bgr(src_bgr.at<cv::Vec3b>(y, edge_x)))
        {
            seen_red = true;
            top_red_y = y;
            continue;
        }
        if(seen_red)
        {
            return top_red_y; // 从下往上找到红色转非红色前的最后一个红点：作为该列红块上沿
        }
    }

    return seen_red ? top_red_y : -1;
}

static int get_red_edge_connected_side(int edge_x, int edge_y);

static bool is_red_edge_connected_to_track_edge(int edge_x, int edge_y)
{
#if RED_EDGE_REJECT_TRACK_CONNECTED
    return get_red_edge_connected_side(edge_x, edge_y) != 0; // 分类红块排除只判断当前红点是否贴近任意原始边线，避免红色路障误触发推理
#else
    (void)edge_x;
    (void)edge_y;
    return false;
#endif
}

static int get_red_edge_connected_side(int edge_x, int edge_y)
{
    const int x_gap_limit = (RED_EDGE_TRACK_CONNECT_X_GAP > 0) ? RED_EDGE_TRACK_CONNECT_X_GAP : 0; // 横向贴边阈值（单位：像素列）：局部限幅，避免异常配置导致负阈值
    const int y_gap_limit = (RED_EDGE_TRACK_CONNECT_Y_GAP > 0) ? RED_EDGE_TRACK_CONNECT_Y_GAP : 0; // 纵向贴边阈值（单位：像素行）：只比较候选点附近边线
    for(int i = 0; i < Lnum_raw_for_red; i++)
    {
        const int lx = (int)(L_line_raw_for_red[i][0] + 0.5f); // 左原始边线当前点 x（单位：像素列）：使用 touxian() 前坐标，与红色跳变点同一坐标系
        const int ly = (int)(L_line_raw_for_red[i][1] + 0.5f); // 左原始边线当前点 y（单位：像素行）：用于判断是否为同一高度附近的连接
        if(std::abs(ly - edge_y) <= y_gap_limit && std::abs(lx - edge_x) <= x_gap_limit)
        {
            return 1; // 红点贴近左边线：按左侧路障处理，方向给 1
        }
    }
    for(int i = 0; i < Rnum_raw_for_red; i++)
    {
        const int rx = (int)(R_line_raw_for_red[i][0] + 0.5f); // 右原始边线当前点 x（单位：像素列）：使用 touxian() 前坐标，与红色跳变点同一坐标系
        const int ry = (int)(R_line_raw_for_red[i][1] + 0.5f); // 右原始边线当前点 y（单位：像素行）：用于判断是否为同一高度附近的连接
        if(std::abs(ry - edge_y) <= y_gap_limit && std::abs(rx - edge_x) <= x_gap_limit)
        {
            return -1; // 红点贴近右边线：按右侧路障处理，方向给 -1
        }
    }
    return 0; // 未发现红色跳变点连接当前原始边线
}

static int get_track_width_at_y_from_raw_edges(int y)
{
    if(y < 0 || y >= LCDH)
    {
        return -1;
    }

    int left_x = -1;
    int right_x = -1;
    int best_left_y_gap = 1000;
    int best_right_y_gap = 1000;
    for(int i = 0; i < Lnum_raw_for_red; i++)
    {
        const int ly = (int)(L_line_raw_for_red[i][1] + 0.5f);
        const int y_gap = std::abs(ly - y);
        if(y_gap <= RED_EDGE_TRACK_CONNECT_Y_GAP && y_gap < best_left_y_gap)
        {
            left_x = (int)(L_line_raw_for_red[i][0] + 0.5f);
            best_left_y_gap = y_gap;
        }
    }
    for(int i = 0; i < Rnum_raw_for_red; i++)
    {
        const int ry = (int)(R_line_raw_for_red[i][1] + 0.5f);
        const int y_gap = std::abs(ry - y);
        if(y_gap <= RED_EDGE_TRACK_CONNECT_Y_GAP && y_gap < best_right_y_gap)
        {
            right_x = (int)(R_line_raw_for_red[i][0] + 0.5f);
            best_right_y_gap = y_gap;
        }
    }
    if(left_x < 0 || right_x < 0)
    {
        return -1;
    }
    return std::abs(right_x - left_x);
}

static constexpr float kRedRoiAngleScale = 1.5f;        // 分类 ROI 角度放大：只在红块上沿斜率足够明显时增强斜放目标的贴合度
static constexpr float kRedRoiAngleScaleMinDeg = 10.0f; // 小于该角度不放大，避免近水平目标被噪声带歪
static constexpr int kRedConnectedMinArea = 20;          // 分类 ROI 连通块最小面积：过滤红色噪点
static constexpr int kRedConnectedMinW = 5;              // 分类 ROI 连通块最小宽度：过滤细碎红线
static constexpr int kRedConnectedMinH = 2;              // 分类 ROI 连通块最小高度：过滤单行噪声
static constexpr int kRedConnectedHsvLowMax = 12;        // 减速后分类 ROI 使用 HSV 红色下半区上限：解决反光导致 RGB G/B 偏高漏判
static constexpr int kRedConnectedHsvHighMin = 170;      // 减速后分类 ROI 使用 HSV 红色上半区下限
static constexpr int kRedConnectedHsvSMin = 70;          // HSV 最小饱和度：过滤白色反光
static constexpr int kRedConnectedHsvVMin = 50;          // HSV 最小亮度：过滤暗噪点
static constexpr int kRedBottomBandMaxRise = 5;          // 每列只允许从红块底部向上连续爬 5 行，避免目标图案红色把 ROI 上沿拉高
static constexpr int kRedBottomEnvelopeMaxYJump = 3;     // 底部包络相邻列最大 y 跳变：斜放红块应连续，目标图案红色通常会产生明显断层

static void find_red_binary_edge_trigger_components(const cv::Mat& src_bgr,
                                                    const cv::Mat* binary_image,
                                                    const RedEdgeScanConfig& scan_cfg,
                                                    int slowdown_min_points,
                                                    int trigger_min_points,
                                                    RedTriggerComponent* slowdown_best,
                                                    RedTriggerComponent* trigger_best)
{
    const RedTriggerComponent empty = {false, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    if(slowdown_best) *slowdown_best = empty; // 红块提前减速候选清空：本函数单帧重算，防止上一帧残留
    if(trigger_best) *trigger_best = empty;   // 红块正式触发候选清空：本函数单帧重算，防止上一帧残留
    if(src_bgr.empty() || src_bgr.cols <= 0 || src_bgr.rows <= 0)
    {
        return;
    }

    (void)binary_image; // 现在红块底边直接由彩色图红色像素确定，不再依赖二值白黑跳变
    if(src_bgr.cols <= 2 || src_bgr.rows <= 0)
    {
        return;
    }

    const int scan_start_y = clip(scan_cfg.scan_start_y, 0, src_bgr.rows - 1);                      // 扫描起始行（单位：像素行）：从下往上直接找红块底边
    const int scan_top_y = 0;                                                                       // 红色底边扫描最上边界
    const int scan_x0 = clip(scan_cfg.scan_x_min, 1, src_bgr.cols - 2);                              // 扫描左列（单位：像素列）
    const int scan_x1 = clip(scan_cfg.scan_x_max, scan_x0, src_bgr.cols - 2);                        // 扫描右列（单位：像素列）
    const int scan_y_step = (scan_cfg.scan_y_step > 1) ? scan_cfg.scan_y_step : 1;                   // 纵向扫描步长：默认两行一跳，配置异常时退回逐行
    const int scan_x_step = (scan_cfg.scan_x_step > 1) ? scan_cfg.scan_x_step : 1;                   // 横向扫描步长：320 原图路径用 2，阈值可沿用 160 口径

    RedBottomEdgePoint red_bottom_points[CAMERA_FRAME_W] = {}; // 每列从下往上遇到的第一个红点：直接作为红块底边候选
    uint8_t red_connected_to_track[CAMERA_FRAME_W] = {0}; // 对应红色底边点是否贴近赛道边线
    int red_bottom_count = 0;                    // 红色底边候选点数量（单位：列）：每列最多计 1 个

    for(int x = scan_x0; x <= scan_x1; x += scan_x_step)
    {
        for(int y = scan_start_y; y >= scan_top_y; y -= scan_y_step)
        {
            if(!is_pure_red_pixel_bgr(src_bgr.at<cv::Vec3b>(y, x)))
            {
                continue;
            }

            uint8_t edge_connected = 0;
            const int track_edge_x = clip((int)(x * scan_cfg.track_scale_x + 0.5f), 0, LCDW - 1);
            const int track_edge_y = clip((int)(y * scan_cfg.track_scale_y + 0.5f), 0, LCDH - 1);
            if(is_red_edge_connected_to_track_edge(track_edge_x, track_edge_y))
            {
                edge_connected = 1; // 红色点贴近当前边线，说明更像红色路障连接边线，后面整块不触发分类
            }
            if(red_bottom_count < CAMERA_FRAME_W)
            {
                red_bottom_points[red_bottom_count] = {x, y};
                red_connected_to_track[red_bottom_count] = edge_connected;
                red_bottom_count++;
            }
            break; // 每一列只取第一个红点作为底边，找到后不再继续向上找
        }
    }

    if(red_bottom_count <= 0)
    {
        return;
    }
    const RedBottomEdgeGroup bottom_group = select_red_bottom_edge_group(red_bottom_points, red_bottom_count, scan_x_step);
    if(!bottom_group.valid)
    {
        return;
    }

    bool red_connected_to_track_edge = false;      // 当前候选红色块是否连接边线：一旦贴边，整块按路障特征排除
    for(int i = bottom_group.start_idx; i <= bottom_group.end_idx; i++)
    {
        if(red_connected_to_track[i])
        {
            red_connected_to_track_edge = true;
            break;
        }
    }
    if(red_connected_to_track_edge)
    {
        return; // 红色候选块连接当前边线：通常是红色路障，不生成 ROI、不减速、不触发 NCNN 分类
    }

    int valid_count = 0;                         // 选中红色底边列数（单位：列）：横向不要求连续，作为减速/触发阈值
    int first_x = red_bottom_points[bottom_group.start_idx].x; // 红色底边左端 x
    int last_x = red_bottom_points[bottom_group.end_idx].x;    // 红色底边右端 x
    int first_y = red_bottom_points[bottom_group.start_idx].y; // 红色底边左端 y，后续会用上沿 y 覆盖
    int last_y = red_bottom_points[bottom_group.end_idx].y;    // 红色底边右端 y，后续会用上沿 y 覆盖
    const int middle_idx = bottom_group.start_idx + (bottom_group.point_count / 2);
    const int middle_x = red_bottom_points[middle_idx].x;      // 红色底边中间列 x
    const int middle_y = red_bottom_points[middle_idx].y;      // 红色底边中间列 y
    int min_y = src_bgr.rows - 1;                 // 选中红色底边/上沿点最上方 y（单位：像素行）
    int max_y = 0;                                // 选中红色底边/上沿点最下方 y（单位：像素行）
    int sum_x = 0;                                // 选中红色底边 x 坐标累加值（单位：像素列）
    int sum_y = 0;                                // 选中红色底边 y 坐标累加值（单位：像素行）
    for(int i = bottom_group.start_idx; i <= bottom_group.end_idx; i++)
    {
        const int y = red_bottom_points[i].y;
        if(y < min_y) min_y = y;
        if(y > max_y) max_y = y;
        sum_x += red_bottom_points[i].x;
        sum_y += y;
        valid_count++;
    }

    const int lower_first_y = first_y; // 保存原始红色底边点：后续 first_y 会被上爬结果改成红块上沿
    const int lower_last_y = last_y;   // 保存原始红色底边点：用于彩图传画蓝色红块下沿线
    const int upper_first_y = find_red_upper_edge_y_in_column(src_bgr, first_x, first_y);
    const int upper_middle_y = find_red_upper_edge_y_in_column(src_bgr, middle_x, middle_y);
    const int upper_last_y = find_red_upper_edge_y_in_column(src_bgr, last_x, last_y);
    if(upper_first_y < 0 || upper_last_y < 0)
    {
        return; // 左右两列找不到红色转非红色上沿时，不生成 ROI，避免继续用红块下沿误裁
    }

    first_y = upper_first_y;
    last_y = upper_last_y;
    min_y = first_y < last_y ? first_y : last_y;
    max_y = first_y > last_y ? first_y : last_y;
    if(upper_middle_y >= 0)
    {
        if(upper_middle_y < min_y) min_y = upper_middle_y;
        if(upper_middle_y > max_y) max_y = upper_middle_y;
    }

    const int center_x = (first_x >= 0 && last_x >= first_x) ? ((first_x + last_x) / 2) : (sum_x / valid_count); // ROI 横向中心：优先用左右有效点范围，缺省时用均值
    const int center_y = (valid_count > 0) ? (sum_y / valid_count) : ((min_y + max_y) / 2);                      // 候选纵向中心：当前只用于调试/后续扩展
    RedTriggerComponent candidate = {
        true,
        first_x,
        min_y,
        last_x,
        max_y,
        first_y,
        last_y,
        lower_first_y,
        lower_last_y,
        valid_count,
        center_x,
        center_y
    };

    const int safe_slowdown_points = (slowdown_min_points > 0) ? slowdown_min_points : 1; // 减速触发最少有效列数：避免配置为 0 后任意噪点都触发
    const int safe_trigger_points = (trigger_min_points > 0) ? trigger_min_points : 1;    // 推理触发最少有效列数：避免配置为 0 后任意噪点都触发
    if(slowdown_best && valid_count >= safe_slowdown_points && max_y >= scan_cfg.slowdown_y_min)
    {
        *slowdown_best = candidate; // 有效列数达标且纵坐标足够靠下：只压速度，不直接触发推理
    }
    if(trigger_best && valid_count >= safe_trigger_points && max_y >= scan_cfg.trigger_y_min)
    {
        *trigger_best = candidate; // 有效列数达标且纵坐标足够靠下：后续复用现有 ROI/推理节奏
    }
}

static bool find_red_connected_roi_trigger_component(const cv::Mat& src_bgr,
                                                     const RedEdgeScanConfig& scan_cfg,
                                                     bool use_hsv_red,
                                                     RedTriggerComponent* trigger_best)
{
    const RedTriggerComponent empty = {false, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    if(trigger_best) *trigger_best = empty;
    if(trigger_best == nullptr || src_bgr.empty() || src_bgr.cols <= 2 || src_bgr.rows <= 2)
    {
        return false;
    }

    const int scan_start_y = clip(scan_cfg.scan_start_y, 0, src_bgr.rows - 1);
    const int scan_x0 = clip(scan_cfg.scan_x_min, 1, src_bgr.cols - 2);
    const int scan_x1 = clip(scan_cfg.scan_x_max, scan_x0, src_bgr.cols - 2);
    cv::Mat red_mask = cv::Mat::zeros(src_bgr.rows, src_bgr.cols, CV_8UC1);
    for(int y = 0; y <= scan_start_y; y++)
    {
        const cv::Vec3b* src_row = src_bgr.ptr<cv::Vec3b>(y);
        uint8_t* mask_row = red_mask.ptr<uint8_t>(y);
        for(int x = scan_x0; x <= scan_x1; x++)
        {
            const cv::Vec3b& pixel = src_row[x];
            const bool red_pixel = use_hsv_red ?
                is_red_pixel_hsv_bgr(pixel[0],
                                     pixel[1],
                                     pixel[2],
                                     kRedConnectedHsvLowMax,
                                     kRedConnectedHsvHighMin,
                                     kRedConnectedHsvSMin,
                                     kRedConnectedHsvVMin) :
                is_pure_red_pixel_bgr(pixel);
            if(red_pixel)
            {
                mask_row[x] = 255;
            }
        }
    }

    const cv::Mat close_kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
    const cv::Mat open_kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(2, 2));
    cv::morphologyEx(red_mask, red_mask, cv::MORPH_CLOSE, close_kernel, cv::Point(-1, -1), 1);
    cv::morphologyEx(red_mask, red_mask, cv::MORPH_OPEN, open_kernel, cv::Point(-1, -1), 1);

    cv::Mat labels;
    cv::Mat stats;
    cv::Mat centroids;
    const int component_count = cv::connectedComponentsWithStats(red_mask, labels, stats, centroids, 8, CV_32S);
    if(component_count <= 1)
    {
        return false;
    }

    float best_score = -1000000.0f;
    RedTriggerComponent best = empty;
    for(int label = 1; label < component_count; label++)
    {
        const int box_x = stats.at<int>(label, cv::CC_STAT_LEFT);
        const int box_y = stats.at<int>(label, cv::CC_STAT_TOP);
        const int box_w = stats.at<int>(label, cv::CC_STAT_WIDTH);
        const int box_h = stats.at<int>(label, cv::CC_STAT_HEIGHT);
        const int pixel_area = stats.at<int>(label, cv::CC_STAT_AREA);
        if(pixel_area < kRedConnectedMinArea || box_w < kRedConnectedMinW || box_h < kRedConnectedMinH)
        {
            continue;
        }
        const int box_bottom_y = box_y + box_h - 1;
        if(box_bottom_y < scan_cfg.trigger_y_min)
        {
            continue; // 连通块还太远时只允许旧链提前减速，不裁分类 ROI
        }

        bool connected_to_track = false;
        int column_x[CAMERA_FRAME_W] = {0};
        int column_lower_y[CAMERA_FRAME_W] = {0};
        int total_columns = 0;

        for(int x = box_x; x < box_x + box_w; x++)
        {
            int col_lower_y = -1;
            for(int y = box_y; y < box_y + box_h; y++)
            {
                if(labels.at<int>(y, x) != label)
                {
                    continue;
                }
                const int track_edge_x = clip((int)(x * scan_cfg.track_scale_x + 0.5f), 0, LCDW - 1);
                const int track_edge_y = clip((int)(y * scan_cfg.track_scale_y + 0.5f), 0, LCDH - 1);
                if(is_red_edge_connected_to_track_edge(track_edge_x, track_edge_y))
                {
                    connected_to_track = true;
                    break;
                }
                if(col_lower_y < 0 || y > col_lower_y)
                {
                    col_lower_y = y;
                }
            }
            if(connected_to_track)
            {
                break;
            }
            if(col_lower_y < 0)
            {
                continue;
            }
            if(total_columns < CAMERA_FRAME_W)
            {
                column_x[total_columns] = x;
                column_lower_y[total_columns] = col_lower_y;
                total_columns++;
            }
        }

        const RedColumnEnvelopeRun bottom_run =
            select_red_lower_envelope_run(column_x,
                                          column_lower_y,
                                          total_columns,
                                          kRedConnectedMinW,
                                          kRedBottomEnvelopeMaxYJump);
        if(connected_to_track || !bottom_run.valid)
        {
            continue;
        }

        int first_x = -1;
        int last_x = -1;
        int first_upper_y = -1;
        int last_upper_y = -1;
        int first_lower_y = -1;
        int last_lower_y = -1;
        int column_count = 0;
        int min_upper_y = src_bgr.rows - 1;
        int max_upper_y = 0;
        int sum_lower_y = 0;
        double sum_x = 0.0;
        double sum_y = 0.0;
        double sum_x2 = 0.0;
        double sum_xy = 0.0;

        for(int i = bottom_run.start_idx; i <= bottom_run.end_idx; i++)
        {
            const int x = column_x[i];
            const int col_lower_y = column_lower_y[i];
            int col_upper_y = col_lower_y;
            const int bottom_band_top_limit = (col_lower_y - kRedBottomBandMaxRise > box_y) ?
                                              (col_lower_y - kRedBottomBandMaxRise) :
                                              box_y;
            for(int y = col_lower_y - 1; y >= bottom_band_top_limit; y--)
            {
                if(labels.at<int>(y, x) != label)
                {
                    break; // 只取底部红条的连续上沿，避免目标内部红色把上沿拉到识别目标上
                }
                col_upper_y = y;
            }

            if(first_x < 0)
            {
                first_x = x;
                first_upper_y = col_upper_y;
                first_lower_y = col_lower_y;
            }
            last_x = x;
            last_upper_y = col_upper_y;
            last_lower_y = col_lower_y;
            if(col_upper_y < min_upper_y) min_upper_y = col_upper_y;
            if(col_upper_y > max_upper_y) max_upper_y = col_upper_y;
            sum_x += x;
            sum_y += col_upper_y;
            sum_x2 += (double)x * (double)x;
            sum_xy += (double)x * (double)col_upper_y;
            sum_lower_y += col_lower_y;
            column_count++;
        }

        if(column_count < kRedConnectedMinW || first_x < 0 || last_x <= first_x)
        {
            continue;
        }

        const double denom = (double)column_count * sum_x2 - sum_x * sum_x;
        double slope = 0.0;
        double intercept = sum_y / (double)column_count;
        if(std::fabs(denom) > 0.0001)
        {
            slope = ((double)column_count * sum_xy - sum_x * sum_y) / denom;
            intercept = (sum_y - slope * sum_x) / (double)column_count;
        }
        first_upper_y = clip((int)(slope * (double)first_x + intercept + 0.5), 0, src_bgr.rows - 1);
        last_upper_y = clip((int)(slope * (double)last_x + intercept + 0.5), 0, src_bgr.rows - 1);
        min_upper_y = first_upper_y < last_upper_y ? first_upper_y : last_upper_y;
        max_upper_y = first_upper_y > last_upper_y ? first_upper_y : last_upper_y;

        const int center_x = (first_x + last_x) / 2;
        const int center_y = (int)(sum_y / (double)column_count + 0.5);
        RedTriggerComponent candidate = {
            true,
            first_x,
            min_upper_y,
            last_x,
            max_upper_y,
            first_upper_y,
            last_upper_y,
            first_lower_y,
            last_lower_y,
            column_count,
            center_x,
            center_y
        };

        const float center_score = (float)std::abs(center_x - (src_bgr.cols / 2));
        const float lower_y_score = (column_count > 0) ? ((float)sum_lower_y / (float)column_count) : (float)box_bottom_y;
        const float score = (float)column_count * 8.0f + lower_y_score * 2.0f +
                            (float)(last_x - first_x + 1) - center_score * 1.5f;
        if(score > best_score)
        {
            best_score = score;
            best = candidate;
        }
    }

    if(!best.valid)
    {
        return false;
    }
    *trigger_best = best;
    return true;
}

static int find_luzhang_red_connected_dir()
{
    if(frame2.empty())
    {
        return 0; // 当前没有有效彩色图时不允许进入路障，避免只靠二值跳变误判
    }

    const int scan_start_y = clip(RED_EDGE_SCAN_START_Y, RED_EDGE_BLACK_RUN_MIN, frame2.rows - 1); // 路障红色连边线扫描起始行（单位：像素行）：复用红块扫描范围
    const int scan_top_y = RED_EDGE_BLACK_RUN_MIN;                                                 // 扫描最上边界（单位：像素行）：保留连续黑点检查空间
    const int scan_x0 = clip(RED_EDGE_SCAN_X_MIN, 1, frame2.cols - 2);                              // 扫描左列（单位：像素列）：复用红块扫描范围，减少算力
    const int scan_x1 = clip(RED_EDGE_SCAN_X_MAX, scan_x0, frame2.cols - 2);                        // 扫描右列（单位：像素列）：复用红块扫描范围，减少算力
    const int black_run_min = (RED_EDGE_BLACK_RUN_MIN > 1) ? RED_EDGE_BLACK_RUN_MIN : 1;            // 连续黑点确认长度（单位：像素行）：与分类红块保持一致
    const int y_min = clip(LUZHANG_RED_CONNECTED_Y_MIN, 0, frame2.rows - 1);                        // 路障确认纵坐标阈值（单位：像素行）：最终用最大红点 y 与它比较
    int max_connected_y = -1;                                                                       // 本帧红色连边线点最大 y（单位：像素行）：越大越靠近车
    int max_connected_side = 0;                                                                     // 最大 y 对应的连接侧：1=左边线，-1=右边线，0=未命中

    for(int x = scan_x0; x <= scan_x1; x++)
    {
        int column_scan_start_y = scan_start_y; // 当前列起扫行（单位：像素行）：路障只找红色连边线，保持从底部附近向上扫描
        if(Pixle[column_scan_start_y][x] == 0)
        {
            if(column_scan_start_y <= scan_top_y || Pixle[column_scan_start_y - 1][x] == 0)
            {
                continue; // 起点和上一行都是黑色：当前列没有稳定白黑跳变起点，直接换下一列
            }
            column_scan_start_y--; // 起点黑但上一行是白：上移 1 行兼容边缘抖动
        }

        for(int y = column_scan_start_y; y >= scan_top_y; y--)
        {
            if(Pixle[y][x] == 0)
            {
                continue; // 当前不是白点，不能作为“白黑黑”的白侧边界
            }

            bool black_run_ok = true; // 白点上方是否满足连续黑点：过滤二值噪声
            for(int k = 1; k <= black_run_min; k++)
            {
                if((y - k) < 0 || Pixle[y - k][x] != 0)
                {
                    black_run_ok = false;
                    break;
                }
            }
            if(!black_run_ok)
            {
                continue;
            }

            if(is_red_near_binary_edge(frame2, x, y))
            {
                const int side = get_red_edge_connected_side(x, y); // 路障唯一确认条件：红色白黑跳变点必须贴近左/右原始边线
                if(side != 0)
                {
                    if(y > max_connected_y)
                    {
                        max_connected_y = y;      // 记录本帧最靠近车的红色连边线点，后面统一用最大纵坐标判断是否进路障
                        max_connected_side = side; // 路障左右方向跟随最大纵坐标红点连接的边线
                    }
                }
            }
            break; // 每列只取第一个白黑跳变点，和分类红块扫描保持低算力方式一致
        }
    }

    if(max_connected_y <= y_min)
    {
        return 0; // 只有最大红点纵坐标超过阈值才进入路障，防止远处红色贴边过早触发
    }

    const int connected_width = get_track_width_at_y_from_raw_edges(max_connected_y);
    return (connected_width >= 0 && connected_width <= 20) ? max_connected_side : 0; // 路障红点附近路宽必须压到 20 以内才允许触发
}

static void clear_red_roi_cache_and_preview()
{
    g_red_infer_ready_cache = 0;          // 默认清空“本帧可推理”事件，防止旧 ROI 被重复消费
    g_red_roi_preview_active = 0;         // 默认关闭裁剪框显示，未达阈值时继续发整帧图像
    g_red_roi64_cache.release();          // 清空 48x48 分类输入缓存，避免外层误用上一帧 ROI
    g_red_roi_box_x = 0;                  // 清空 ROI 框左上角 x：避免红块消失后还沿用上一帧方框
    g_red_roi_box_y = 0;                  // 清空 ROI 框左上角 y：避免红块消失后还沿用上一帧方框
    g_red_roi_box_w = 0;                  // 清空 ROI 框宽度：未触发时不画框
    g_red_roi_box_h = 0;                  // 清空 ROI 框高度：未触发时不画框
    g_red_upper_edge_active = 0;           // 清空红块上沿线：未触发时不画上沿依据线
    g_red_upper_edge_x[0] = g_red_upper_edge_x[1] = 0;
    g_red_upper_edge_y[0] = g_red_upper_edge_y[1] = 0;
    g_red_lower_edge_active = 0;           // 清空原始红块下沿线：未触发时不画蓝色下沿
    g_red_lower_edge_x[0] = g_red_lower_edge_x[1] = 0;
    g_red_lower_edge_y[0] = g_red_lower_edge_y[1] = 0;
    for(int i = 0; i < 4; i++)
    {
        g_red_roi_quad_x[i] = 0;          // 清空 ROI 四边形 x：未触发时不画框
        g_red_roi_quad_y[i] = 0;          // 清空 ROI 四边形 y：未触发时不画框
    }
}

static void clear_red_infer_event_only()
{
    g_red_infer_ready_cache = 0;          // 每次检测开始先清空“本次是否触发推理”的事件位，但不立刻清掉上一次的 ROI 框显示
}

static void cache_red_roi_buffers(const cv::Mat& roi_src,
                                  int box_x,
                                  int box_y,
                                  int box_w,
                                  int box_h,
                                  const RedRoiCorners& roi_corners,
                                  const RedUpperEdgeLine& upper_edge_line,
                                  const RedLowerEdgeLine& lower_edge_line)
{
    cv::resize(roi_src, g_red_roi64_cache, cv::Size(48, 48), 0, 0, cv::INTER_LINEAR); // 分类输入固定为 48x48，和现有 NCNN 入口保持一致
#if SAVE_RED_TRIGGER_FULL_FRAME_ONCE
    static uint8_t full_frame_saved_once = 0; // 整帧备份状态：只保存首次红块 ROI 生成同帧原图，避免每帧写文件拖慢整车主流程
    const cv::Mat* full_frame_src = !frame.empty() ? &frame : (!frame2.empty() ? &frame2 : nullptr); // 备份优先使用摄像头原图，原图为空时退回当前工作帧
    if(!full_frame_saved_once && full_frame_src != nullptr && !full_frame_src->empty())
    {
        const bool save_ok = cv::imwrite(RED_TRIGGER_FULL_FRAME_SAVE_PATH, *full_frame_src); // 保存当前整帧 BGR 图像：不经过上位机 RGB565，不叠加边线/ROI 框
        full_frame_saved_once = save_ok ? 1 : 0;                                            // 保存失败时允许下一次 ROI 生成后重试，防止目录暂时不可写导致没有备份
        printf("[整帧备份] 红块触发整帧已备份: %s，尺寸=%dx%d，结果=%s\r\n",
               RED_TRIGGER_FULL_FRAME_SAVE_PATH,
               full_frame_src->cols,
               full_frame_src->rows,
               save_ok ? "成功" : "失败");
    }
#endif
    g_red_roi_box_x = clip(box_x, 0, CAMERA_FRAME_W - 1);                   // 记录 ROI 框左上角 x：以 320x240 原图坐标系为准，供彩图传画框
    g_red_roi_box_y = clip(box_y, 0, CAMERA_FRAME_H - 1);                   // 记录 ROI 框左上角 y：以 320x240 原图坐标系为准，供彩图传画框
    g_red_roi_box_w = clip(box_w, 1, CAMERA_FRAME_W - g_red_roi_box_x);     // 记录 ROI 框宽度：限制在 320x240 图像内部
    g_red_roi_box_h = clip(box_h, 1, CAMERA_FRAME_H - g_red_roi_box_y);     // 记录 ROI 框高度：限制在 320x240 图像内部
    const float quad_x[4] = {roi_corners.top_left_x, roi_corners.top_right_x, roi_corners.bottom_right_x, roi_corners.bottom_left_x};
    const float quad_y[4] = {roi_corners.top_left_y, roi_corners.top_right_y, roi_corners.bottom_right_y, roi_corners.bottom_left_y};
    for(int i = 0; i < 4; i++)
    {
        g_red_roi_quad_x[i] = clip((int)(quad_x[i] + 0.5f), 0, CAMERA_FRAME_W - 1); // 记录真实 ROI 四边形 x，用于彩图传画线
        g_red_roi_quad_y[i] = clip((int)(quad_y[i] + 0.5f), 0, CAMERA_FRAME_H - 1); // 记录真实 ROI 四边形 y，用于彩图传画线
    }
    g_red_upper_edge_active = upper_edge_line.valid ? 1 : 0;
    if(g_red_upper_edge_active)
    {
        g_red_upper_edge_x[0] = clip((int)(upper_edge_line.left_x + 0.5f), 0, CAMERA_FRAME_W - 1);
        g_red_upper_edge_y[0] = clip((int)(upper_edge_line.left_y + 0.5f), 0, CAMERA_FRAME_H - 1);
        g_red_upper_edge_x[1] = clip((int)(upper_edge_line.right_x + 0.5f), 0, CAMERA_FRAME_W - 1);
        g_red_upper_edge_y[1] = clip((int)(upper_edge_line.right_y + 0.5f), 0, CAMERA_FRAME_H - 1);
    }
    g_red_lower_edge_active = lower_edge_line.valid ? 1 : 0;
    if(g_red_lower_edge_active)
    {
        g_red_lower_edge_x[0] = clip((int)(lower_edge_line.left_x + 0.5f), 0, CAMERA_FRAME_W - 1);
        g_red_lower_edge_y[0] = clip((int)(lower_edge_line.left_y + 0.5f), 0, CAMERA_FRAME_H - 1);
        g_red_lower_edge_x[1] = clip((int)(lower_edge_line.right_x + 0.5f), 0, CAMERA_FRAME_W - 1);
        g_red_lower_edge_y[1] = clip((int)(lower_edge_line.right_y + 0.5f), 0, CAMERA_FRAME_H - 1);
    }
}

static bool build_red_roi_from_component(const cv::Mat& src_bgr,
                                         const RedTriggerComponent& trigger_comp,
                                         int roi_w,
                                         int roi_h,
                                         int roi_bottom_margin)
{
    if(src_bgr.empty() || !trigger_comp.valid)
    {
        return false;
    }

    const int rows = src_bgr.rows;
    const int cols = src_bgr.cols;
    const RedUpperEdgeLine upper_edge_line = make_red_upper_edge_line(trigger_comp);
    const RedLowerEdgeLine lower_edge_line = make_red_lower_edge_line(trigger_comp);
    if(!upper_edge_line.valid)
    {
        return false;
    }
    const RedRoiCorners roi_corners = make_red_roi_corners_scaled_angle(trigger_comp,
                                                                        roi_w,
                                                                        roi_h,
                                                                        roi_bottom_margin,
                                                                        kRedRoiAngleScale,
                                                                        kRedRoiAngleScaleMinDeg);
    if(!roi_corners.valid)
    {
        return false;
    }

    const cv::Point2f top_left(roi_corners.top_left_x, roi_corners.top_left_y);
    const cv::Point2f top_right(roi_corners.top_right_x, roi_corners.top_right_y);
    const cv::Point2f bottom_right(roi_corners.bottom_right_x, roi_corners.bottom_right_y);
    const cv::Point2f bottom_left(roi_corners.bottom_left_x, roi_corners.bottom_left_y);

    const bool corners_inside =
        top_left.x >= 0.0f && top_left.x <= (float)(cols - 1) &&
        top_left.y >= 0.0f && top_left.y <= (float)(rows - 1) &&
        top_right.x >= 0.0f && top_right.x <= (float)(cols - 1) &&
        top_right.y >= 0.0f && top_right.y <= (float)(rows - 1) &&
        bottom_right.x >= 0.0f && bottom_right.x <= (float)(cols - 1) &&
        bottom_right.y >= 0.0f && bottom_right.y <= (float)(rows - 1) &&
        bottom_left.x >= 0.0f && bottom_left.x <= (float)(cols - 1) &&
        bottom_left.y >= 0.0f && bottom_left.y <= (float)(rows - 1);
    if(!corners_inside)
    {
        return false;
    }

    cv::Point2f src_pts[3] = {
        top_left,
        top_right,
        bottom_left
    };
    cv::Point2f dst_pts[3] = {
        cv::Point2f(0.0f, 0.0f),
        cv::Point2f((float)roi_w - 1.0f, 0.0f),
        cv::Point2f(0.0f, (float)roi_h - 1.0f)
    };

    cv::Mat roi;
    const cv::Mat transform = cv::getAffineTransform(src_pts, dst_pts);
    cv::warpAffine(src_bgr, roi, transform, cv::Size(roi_w, roi_h), cv::INTER_LINEAR, cv::BORDER_REPLICATE);

    float min_box_x = top_left.x;
    float max_box_x = top_left.x;
    float min_box_y = top_left.y;
    float max_box_y = top_left.y;
    const cv::Point2f box_corners[3] = {top_right, bottom_right, bottom_left};
    for(int i = 0; i < 3; i++)
    {
        if(box_corners[i].x < min_box_x) min_box_x = box_corners[i].x;
        if(box_corners[i].x > max_box_x) max_box_x = box_corners[i].x;
        if(box_corners[i].y < min_box_y) min_box_y = box_corners[i].y;
        if(box_corners[i].y > max_box_y) max_box_y = box_corners[i].y;
    }

    const int box_x0 = clip((int)std::floor(min_box_x), 0, cols - 1);
    const int box_y0 = clip((int)std::floor(min_box_y), 0, rows - 1);
    const int box_x1 = clip((int)std::ceil(max_box_x), 0, cols - 1);
    const int box_y1 = clip((int)std::ceil(max_box_y), 0, rows - 1);
    const int box_w = box_x1 - box_x0 + 1;
    const int box_h = box_y1 - box_y0 + 1;
    if(roi.empty() || box_w <= 0 || box_h <= 0)
    {
        return false;
    }

    cache_red_roi_buffers(roi, box_x0, box_y0, box_w, box_h, roi_corners, upper_edge_line, lower_edge_line);
    return !g_red_roi64_cache.empty();
}

static void trigger_red_pid_brake_debug()
{
#if RED_TRIGGER_PID_BRAKE_DEBUG
    g_red_trigger_pid_brake_active = 1; // 红块蜂鸣同帧进入 PID 刹停锁定：速度目标持续为 0，但不退出主程序，方便继续看图传和推理结果
    speed_act = 0.0f;                   // 立即清图像线程速度目标：减少从触发到 2ms 内环读取之间的残留速度窗口
    g_yaw_rate_target_snapshot = 0.0f;  // 同步清目标角速度：刹停阶段不再叠加方向环差速
    g_yaw_rate_target_raw_snapshot = 0.0f; // 平滑前目标同步清零，避免刹停示波器误读为仍有外环目标
    fuya_dutyL1 = 500;                  // 红块刹停时负压/电调回停车值，避免停车后负压继续工作
    fuya_dutyR1 = 500;                  // 右侧停车值同步维护，保持状态变量一致
#endif
}

static void update_red_roi_cache_and_preview()
{
    static int red_streak = 0;
    static int red_miss_streak = 0;       // 红块连续丢失计数：只有连续丢失达到阈值才真正判定“红块消失”
    static int infer_tick = 0;
    static bool active = false;
    static bool cooldown = false;
    static bool seen_red_disappear_after_lock = false;
    static bool red_slowdown_timeout_lock = false; // 红块减速超时锁：累计超过最大里程后，即使同一红块仍满足阈值也不允许立刻重新减速，等红块消失后释放
    clear_red_infer_event_only(); // 每次红块检测只先清空“本次推理事件”，ROI 框和缓存等到确认丢失后再清，避免上位机框闪烁

    if(frame2.empty())
    {
        g_red_slowdown_active = 0; // 图像为空时直接退出提前减速：避免摄像头异常后保留旧减速状态
        g_red_slowdown_hold_distance = 0; // 图像异常时清空红块减速保持里程：下一次正常采集重新开始计数
        red_slowdown_timeout_lock = false; // 图像异常视为本轮红块结束，下次恢复采集允许重新触发减速
        clear_red_roi_cache_and_preview(); // 当前帧彩色图为空时才整包清空，避免继续沿用旧 ROI
        return;
    }
    if(luzhang != 0 || podao != PODAO_NONE)
    {
        g_red_slowdown_active = 0;          // 路障/坡道状态下不允许红块提前减速抢控制：避免分类链干扰高优先级元素
        g_red_slowdown_hold_distance = 0;   // 高优先级元素接管后提前减速立即结束：后续速度由对应固定速度接管
        red_slowdown_timeout_lock = false;  // 高优先级元素已经接管本轮红色目标，退出后允许下一目标重新触发减速
        red_streak = 0;                     // 清空红块连续触发计数：元素结束后必须重新满足阈值才允许推理
        infer_tick = 0;                     // 清空推理节流计数：避免元素期间累计到节流拍
        active = false;                     // 关闭当前红块活动态：路障/坡道优先级高于分类准备态
        g_class_prepare_active = 0;         // 高优先级元素状态不使用分类近预瞄准备态，防止控制点被提前收近
        clear_red_roi_cache_and_preview();  // 高优先级元素状态禁止触发推理，同时关闭旧 ROI 框，避免误以为分类链仍在工作
        return;
    }

    RedTriggerComponent slowdown_comp = {false, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}; // 红块提前减速候选：继续沿用旧扫描链，只负责减速
    RedTriggerComponent trigger_comp = {false, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};  // 分类触发候选：由连通块上沿拟合生成；减速触发后改用 HSV 抗反光
    const RedEdgeScanConfig scan_160 = make_red_edge_scan_config_160();
    find_red_binary_edge_trigger_components(frame2, nullptr, scan_160, RED_EDGE_SLOWDOWN_MIN_POINTS, RED_EDGE_TRIGGER_MIN_POINTS, &slowdown_comp, nullptr);
    const bool use_hsv_for_connected_roi = (g_red_slowdown_enable != 0) &&
                                           (slowdown_comp.valid || g_red_slowdown_active);
    find_red_connected_roi_trigger_component(frame2, scan_160, use_hsv_for_connected_roi, &trigger_comp);
    if(!g_red_slowdown_enable)
    {
        slowdown_comp.valid = false;     // 关闭红块提前减速时只屏蔽减速候选，不影响 trigger_comp 后续触发 ROI、推理和分类绕行
        g_red_slowdown_active = 0;       // 确保速度决策不会继续沿用上一次减速状态
        g_red_slowdown_hold_distance = 0; // 关闭减速时清空保持里程，后续重新打开从 0 开始
        red_slowdown_timeout_lock = false; // 关闭减速时释放超时锁，避免重新打开后被旧锁挡住
    }
    if(!slowdown_comp.valid)
    {
        red_slowdown_timeout_lock = false; // 当前红块已不满足减速阈值，释放超时锁，下一次新红块可重新进入提前减速
    }
    if(g_task_mode != TASK_MODE_NONE)
    {
        g_red_slowdown_active = 0;       // 模型已经置分类任务标志，提前减速结束，避免继续叠加到分类绕行/直行任务上
        g_red_slowdown_hold_distance = 0; // 分类任务接管后清空减速累计里程，下一个红块重新计数
        red_slowdown_timeout_lock = false; // 模型任务接管说明本轮减速完成，不保留超时锁
    }
    else if(g_red_slowdown_active)
    {
        g_red_slowdown_hold_distance += get_encoder_step_abs_sum(); // 减速保持期间按左右编码器绝对步数累计，用于模型未及时返回时强制退出
        if(g_red_slowdown_hold_distance >= g_red_slowdown_hold_distance_max)
        {
            g_red_slowdown_active = 0;       // 超过最大保持里程仍未进入分类任务，强制结束提前减速，防止整段赛道长期低速
            g_red_slowdown_hold_distance = 0; // 超时结束后清零，等待下一次有效红块重新触发
            red_slowdown_timeout_lock = true; // 同一红块仍在画面内时禁止马上重新触发，确保“超过里程强行结束”真正生效
        }
    }
    else
    {
        g_red_slowdown_hold_distance = 0; // 未处于提前减速状态时保持累计为 0，便于调试观察
    }

    if(slowdown_comp.valid && g_task_mode == TASK_MODE_NONE && !red_slowdown_timeout_lock)
    {
        const uint8_t slowdown_was_active = g_red_slowdown_active; // 红块提前减速上一状态：只在 0->1 的触发瞬间打印阈值信息
        g_red_slowdown_active = 1;    // 红块超过提前减速阈值：从本帧速度决策开始叠加减速系数
        if(!slowdown_was_active)
        {
            g_red_slowdown_hold_distance = 0; // 本轮首次触发提前减速时从 0 开始累计保持里程，后续即使红块离开画面也继续保持
        }
#if RED_SLOWDOWN_PRINT_ENABLE
        if(!slowdown_was_active)
        {
            printf("检测到红块开始减速：有效列数=%d，最大纵坐标=%d，阈值=列数>=%d且y>=%d，减速系数=%.2f\n",
                   slowdown_comp.area,
                   slowdown_comp.maxy,
                   RED_EDGE_SLOWDOWN_MIN_POINTS,
                   RED_EDGE_SLOWDOWN_Y_MIN,
                   g_red_slowdown_speed_scale);
            fflush(stdout);
        }
#endif
    }
    bool red_ok = trigger_comp.valid && !frame.empty(); // 正式识别触发直接来自 160x120 检测结果，不再额外跑 320x240 原图复核

    bool roi_cached = false; // 当前帧是否成功生成了 ROI 缓存：同时决定能否图传 ROI 和能否触发本帧推理
    if(red_ok)
    {
        const int roi_w = RED_ROI_BOX_W * CAMERA_TO_TRACK_SCALE;                     // ROI 宽度：宏按 160 口径调参，320 原图裁剪时乘 2 保持物理范围
        const int roi_h = RED_ROI_BOX_H * CAMERA_TO_TRACK_SCALE;                     // ROI 高度：宏按 160 口径调参，320 原图裁剪时乘 2 保持物理范围
        const int roi_bottom_margin = RED_ROI_BOTTOM_MARGIN * CAMERA_TO_TRACK_SCALE; // ROI 底边偏移：当前默认 0，不再把框整体上移
        const RedTriggerComponent trigger_comp_320 = scale_red_trigger_component_2x(trigger_comp); // 160x120 定位结果映射到 320x240，用于原图裁剪和彩图传框选
        if(!build_red_roi_from_component(frame, trigger_comp_320, roi_w, roi_h, roi_bottom_margin))
        {
            red_ok = false; // 上沿宽度不足时斜率不可靠，本帧不生成 ROI
        }
        else
        {
            roi_cached = !g_red_roi64_cache.empty();
        }
    }

    if(red_ok && roi_cached)
    {
        red_miss_streak = 0; // 当前帧拿到了稳定红块和有效 ROI，说明红块仍然存在，丢失计数清零
    }
    else
    {
        red_miss_streak++;   // 当前检测周期未拿到有效 ROI：先记一次丢失，但先不立即判定消失
    }

    const bool red_confirmed_visible = (red_ok && roi_cached);                      // 当前检测周期确实识别到稳定红块并完成裁剪
    const bool red_confirmed_lost = (red_miss_streak >= RED_LOST_CONFIRM_FRAMES);   // 只有连续丢失达到阈值后，才认为红块真正离场
    const bool red_hold_previous = (!red_confirmed_visible && !red_confirmed_lost); // 中间态：大概率是检测抖动，继续保留上一帧 ROI 框和锁状态
    // 有效推理完成后进入推理锁：不再对当前红块重复推理。
    // 必须等“当前红块消失”并且“下一个红块连续触发到阈值”后，才解锁并再次推理。
    if(g_infer_lock)
    {
        // 先等当前红块彻底消失
        if(!seen_red_disappear_after_lock)
        {
            if(red_hold_previous)
            {
                g_red_roi_preview_active = (g_red_roi_box_w > 0 && g_red_roi_box_h > 0) ? 1 : 0; // 短暂抖动期间继续显示上一帧 ROI 框，避免图传一闪一闪
                return;
            }
            if(red_confirmed_lost)
            {
                seen_red_disappear_after_lock = true;
                red_streak = 0;
                infer_tick = 0;
                active = false;
                clear_red_roi_cache_and_preview(); // 已确认离场才真正清掉 ROI 框和缓存，防止短抖动导致提前解锁
                return;
            }
            g_red_roi_preview_active = red_confirmed_visible ? 1 : g_red_roi_preview_active; // 当前红块仍在场时继续显示 ROI 预览，且短期内不因检测抖动熄灭
            return;
        }

        // 已经消失后，继续等待下一个红块出现并满足连续帧触发
        if(red_hold_previous || red_confirmed_lost)
        {
            red_streak = 0;
            infer_tick = 0;
            active = false;
            if(red_confirmed_lost)
            {
                clear_red_roi_cache_and_preview(); // 锁后等待下一红块期间，确认当前场景无红块时关闭旧框
            }
            return;
        }

        red_streak++;
        if(red_streak < RED_TRIGGER_MIN_FRAMES)
        {
            return;
        }

        g_red_roi_preview_active = roi_cached ? 1 : 0;        // 下一红块达到阈值后立即切换 ROI 预览，方便观察本次真正输入的裁剪区域
        if(red_streak == RED_TRIGGER_MIN_FRAMES)
        {
            trigger_beep_event(RED_TRIGGER_BEEP_HOLD_FRAMES, "红块分类触发"); // 红块重新达到触发阈值时蜂鸣器短响，提示“即将开始新一轮分类”
            trigger_red_pid_brake_debug(); // 红块阈值触发蜂鸣时进入 PID 速度目标 0 刹停调试，程序继续推理/图传
        }

        // 下一红块已确认：清除上一次推理完成事件，并解锁开始新一轮推理
        g_infer_done = 0;
        g_infer_lock = 0;
        seen_red_disappear_after_lock = false;
        active = true;
        infer_tick = 0;
        g_class_prepare_active = 1; // 下一红块已确认但推理结果还未返回：提前进入近预瞄准备态，降低后续绕行控制滞后
        if(roi_cached)
        {
            g_red_infer_ready_cache = 1; // 解锁后的第一帧直接允许推理，保持你原来“达到阈值就尽快推理”的行为
        }
        return;
    }

    if(red_hold_previous)
    {
        g_red_roi_preview_active = (g_red_roi_box_w > 0 && g_red_roi_box_h > 0) ? 1 : 0; // 普通状态下单次抖动也继续保留上一帧 ROI 框，避免框闪烁
        return;
    }

    if(red_confirmed_lost)
    {
        red_streak = 0;
        infer_tick = 0;
        if(active) cooldown = true;
        active = false;
        g_class_prepare_active = 0; // 红块确认离场后取消准备态，避免没有分类结果时继续使用近预瞄影响普通巡线
        clear_red_roi_cache_and_preview(); // 确认连续丢失后再关闭 ROI 框和缓存
        if(cooldown)
        {
            // 等红块消失一个周期后解除冷却
            cooldown = false;
        }
        return;
    }

    if(cooldown)
    {
        return;
    }

    red_streak++;
    if(red_streak >= RED_TRIGGER_MIN_FRAMES)
    {
        if(!active) infer_tick = 0;
        active = true;
        g_red_roi_preview_active = red_confirmed_visible ? 1 : g_red_roi_preview_active; // 红块达阈值后显示当前 ROI 框；短暂检测抖动时保留上一帧框
        if(red_streak == RED_TRIGGER_MIN_FRAMES)
        {
            trigger_beep_event(RED_TRIGGER_BEEP_HOLD_FRAMES, "红块分类触发"); // 首次达到红块触发阈值时蜂鸣器报警，便于你在赛道边调阈值
            trigger_red_pid_brake_debug(); // 红块阈值触发蜂鸣时进入 PID 速度目标 0 刹停调试，程序继续推理/图传
        }
        g_class_prepare_active = 1; // 红块已稳定触发但 NCNN 结果未返回：本帧先缩短预瞄，让控制点先进入待绕行响应区
    }

    if(!active)
    {
        return;
    }

    infer_tick++;
    if(infer_tick % RED_INFER_EVERY_N != 0)
    {
        return;
    }
    if(roi_cached)
    {
        g_red_infer_ready_cache = 1; // 到达推理节流拍且 ROI 有效时，通知 main.cpp 读取缓存并执行一次推理；只有真正高置信度置标志位后才会进入 g_infer_lock 停止重复推理
    }
}

bool get_red_roi_for_cls(cv::Mat &roi64)
{
#if !CLASSIFY_INFER_ENABLE
    roi64.release(); // 分类总开关关闭时明确返回空 ROI：主循环不会再进入任何 NCNN 前向逻辑
    return false;
#endif
    if(!g_red_infer_ready_cache || g_red_roi64_cache.empty())
    {
        return false;
    }

    g_red_roi64_cache.copyTo(roi64); // 输出当前帧已经缓存好的 48x48 ROI，避免 main.cpp 再重复跑一遍红块检测
    g_red_infer_ready_cache = 0;     // 读走一次后立即清零，保证同一帧不会被重复推理
    return !roi64.empty();
}

bool get_red_roi_for_cls_gated(cv::Mat &roi64, bool *do_infer)
{
    bool ok = get_red_roi_for_cls(roi64);
    if(do_infer) *do_infer = ok;
    return ok;
}

// 结合图像处理 + 纯跟踪误差 + 电机输出（循迹主流程）
void process_track_and_control()
{
    if(g_runtime_shutdown_requested)
    {
        clean_frame(); // 主循环检测到退出请求后不再继续跑图像/控制主链：直接把速度目标保持在安全态
        return;
    }

    static PIDController pid; // 复用纯跟踪误差函数
    // 每帧主循环先处理一次上位机下发参数，让新的 PID 值尽快作用到控制线程。
    poll_and_apply_assistant_pid_params();
    ImageProcess(pid);        // 计算中线/误差/状态机
    //motor_control_callback(); // 输出电机PWM
    send_assistant_scope_uart_once(); // 主循环每帧发送一次串口示波器波形：与图像/策略节奏一致，不占用 2ms 电机内环
    update_main_image_fps_stat(); // 正常循迹模式下统计“整套图像主流程”每秒完成帧数
}

void system_init()
{
    if(!initCamera())
    {
        exit(1);
    }

    apply_track_pid_profile(TRACK_PID_PROFILE_NORMAL); // 启动阶段先显式装载普通巡线参数档：避免首帧图像处理前内环读到旧的临时值
    init_imu_sensor(); // 初始化逐飞 IMU：当前工程只使用 Z 轴角速度参与 2ms 角速度环
    podao_tof_type = podao_tof_dev.init(); // 初始化逐飞 DL1X 测距：失败只会禁用坡道状态机，不阻塞摄像头/循迹/电机主流程
    if(podao_tof_type == NO_FIND_DEVICE)
    {
        printf("[podao] DL1X not found, ramp state disabled\r\n");
    }

    motor_pwm_1.get_dev_info(&motor_1_pwm_info);
    motor_pwm_2.get_dev_info(&motor_2_pwm_info);
    esc_pwm_1.get_dev_info(&esc_1_info);
    esc_pwm_2.get_dev_info(&esc_2_info);
    //esc_pwm_2.get_dev_info(&esc_2_info);
}

void threads_init()
{
    system_init();
    pit_timer_direction.init_ms(8, direction_control_callback);
    pit_timer_inner.init_ms(2, motor_control_callback); // 2ms 电机内环挂正式控制回调：动态速度、缓启动和速度环都从这里进入 PWM 主链
    //pit_timer.init_ms(1,esc_control_callback);
}
