#ifndef IMAGE_H
#define IMAGE_H

#include <cstdint>
#include <csignal>

namespace cv { class Mat; }

#ifndef CLASSIFY_INFER_ENABLE
#define CLASSIFY_INFER_ENABLE 1 // 分类推理总开关：1=启用红块触发+NCNN 推理+分类绕行，0=关闭分类绕行链；红色贴边路障判断仍独立生效
#endif

// 循迹主流程：图像处理 + 误差计算 + 电机输出
void process_track_and_control();
// 运行时退出请求标志：SIGTERM/SIGINT 置 1 后，主循环与 PIT 回调都据此尽快切到安全停机流程
extern volatile sig_atomic_t g_runtime_shutdown_requested;
// 统一安全停机收尾：停止 PIT 回调、清零 PWM/速度目标、释放摄像头与图像缓存
void perform_runtime_shutdown();
// 检测红色块并裁剪 ROI（当前默认 48x48 彩色），用于分类模型
// 需在 image.cpp 中配置 RED_* 宏参数
bool get_red_roi_for_cls(cv::Mat &roi64);
// 带触发/降频/冷却的 ROI 获取：do_infer 为 true 才执行推理
bool get_red_roi_for_cls_gated(cv::Mat &roi64, bool *do_infer);
// 根据推理输出的大类编号与置信度更新标志位（0:weapon, 1:supply, 2:vehicle）
void update_big_class_flags(int big_class, float confidence);
// 兼容旧接口：默认按 100% 置信度处理（建议新代码优先用带 confidence 的接口）
void update_big_class_flags(int big_class);
// 三大类标志位（单次更新后保持 one-hot）
extern volatile uint8_t g_flag_weapon;      // 武器类标志位（0/1）
extern volatile uint8_t g_flag_supply;      // 补给类标志位（0/1）
extern volatile uint8_t g_flag_vehicle;     // 交通工具类标志位（0/1）
extern volatile int g_last_big_class;       // 最近一次有效大类（0/1/2，-1 表示无效）
extern volatile uint8_t g_infer_done;       // 推理完成标志（高置信度置1，下一红块触发新推理前清0）
extern volatile float g_infer_confidence;   // 最近一次推理置信度（0~1）
extern volatile uint8_t g_infer_lock;       // 推理锁标志（锁住后需等待下一个红块再推理）
extern volatile uint8_t g_task_mode;        // 分类任务模式（0无任务/1左绕/2右绕/3直行）
extern volatile int g_task_progress;        // 分类任务执行进度（编码器累计）
void threads_init();

#endif
