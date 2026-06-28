
/*********************************************************************************************************************
* LS2K0300 Opensourec Library 即（LS2K0300 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
*
* 本文件是LS2K0300 开源库的一部分
*
* LS2K0300 开源库 是免费软件
* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
*
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 更多细节请参见 GPL
*
* 您应该在收到本开源库的同时收到一份 GPL 的副本
* 如果没有，请参阅<https://www.gnu.org/licenses/>
*
* 额外注明：
* 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
* 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
* 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
* 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
*
* 文件名称          main
* 公司名称          成都逐飞科技有限公司
* 适用平台          LS2K0300
* 店铺链接          https://seekfree.taobao.com/
*
* 修改记录
* 日期              作者           备注
* 2025-12-27        大W            first version
********************************************************************************************************************/

#include "zf_common_headfile.hpp"
#include <cstdio>
#include <cstdint>
#include <csignal>
#include <cstring>
#include <chrono>
#include <string>
#include <opencv2/opencv.hpp>
#include "../code/image.h"

static void request_runtime_shutdown_main(int signo)
{
    (void)signo;
    g_runtime_shutdown_requested = 1; // 信号处理函数里只置位退出标志：实际硬件释放放回主循环上下文里做，避免异步信号里做复杂操作
}

#if defined(USE_NCNN_INFER) && CLASSIFY_INFER_ENABLE
#include "../code/ncnn_runtime.h"

#define CLASSIFY_RUNTIME_PRINT_ENABLE 1 // 实车分类结果终端打印开关：1=恢复推理结果输出用于红块刹停调试，0=关闭打印；不影响 NCNN 推理和置标志位

static const char* big_class_to_cn_main(int big_class)
{
    switch(big_class)
    {
        case 0: return "武器类";
        case 1: return "补给类";
        case 2: return "交通工具类";
        default: return "未知大类";
    }
}

static std::string normalize_small_label_main(const char* raw_name)
{
    if(raw_name == nullptr)
    {
        return "";
    }

    std::string out;
    bool prev_sep = false; // 连续分隔符合并为一个下划线：兼容 labels 里空格/横杠/大小写混用
    for(const unsigned char ch : std::string(raw_name))
    {
        if((ch >= '0' && ch <= '9') || (ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z'))
        {
            if(ch >= 'A' && ch <= 'Z')
            {
                out.push_back(static_cast<char>(ch - 'A' + 'a'));
            }
            else
            {
                out.push_back(static_cast<char>(ch));
            }
            prev_sep = false;
        }
        else if(!prev_sep)
        {
            out.push_back('_');
            prev_sep = true;
        }
    }

    while(!out.empty() && out.front() == '_')
    {
        out.erase(out.begin());
    }
    while(!out.empty() && out.back() == '_')
    {
        out.pop_back();
    }
    return out;
}

static const char* small_class_to_cn_main(const char* raw_name)
{
    const std::string key = normalize_small_label_main(raw_name);
    if(key == "weapon" || key == "weapons") return "武器";
    if(key == "gun") return "枪";
    if(key == "explosive") return "手榴弹";
    if(key == "dagger") return "匕首";
    if(key == "baton") return "警棍";
    if(key == "fire_axe" || key == "fireaxe") return "消防斧";

    if(key == "supply" || key == "supplies") return "补给";
    if(key == "first_aid" || key == "firstaid") return "急救包";
    if(key == "flashlight") return "手电筒";
    if(key == "walkie_talkie" || key == "walkietalkie") return "对讲机";
    if(key == "vest") return "防弹衣";
    if(key == "binoculars") return "望远镜";
    if(key == "helmet") return "头盔";
    if(key == "digit") return "数字";
    if(key == "letter") return "字母";

    if(key == "vehicle" || key == "vehicles") return "交通工具";
    if(key == "fire_truck" || key == "firetruck") return "消防车";
    if(key == "ambulance") return "救护车";
    if(key == "armored_vehicle" || key == "armoredvehicle") return "装甲车";
    if(key == "motorcycle") return "摩托车";
    if(key == "bike" || key == "bicycle") return "自行车";

    return (raw_name && raw_name[0] != '\0') ? raw_name : "未知小类";
}

static int task_mode_from_big_class_main(int big_class)
{
    switch(big_class)
    {
        case 0: return 1; // 武器类 -> 左绕行
        case 1: return 2; // 补给类 -> 右绕行
        case 2: return 3; // 交通工具类 -> 直行
        default: return 0;
    }
}

static const char* task_mode_to_cn_main(int task_mode)
{
    switch(task_mode)
    {
        case 1: return "左绕行";
        case 2: return "右绕行";
        case 3: return "直行";
        default: return "无任务";
    }
}

static bool is_big3_model_main()
{
    return (ncnn_small_class_count() == 3); // 当前模型输出类别数等于 3 时，按“三大类模型”口径打印，避免终端继续重复显示“小类+大类”
}

static void print_cli_usage_main()
{
    printf("用法：\n");
    printf("  实车运行: ./project\n");
    printf("  单图推理: ./project --infer-image <图片路径> [--model <模型param路径>]\n");
}

static bool load_test_image_as_roi_input_main(const char* image_path, cv::Mat* roi_input, cv::Size* original_size)
{
    if(image_path == nullptr || roi_input == nullptr)
    {
        return false;
    }

    cv::Mat src = cv::imread(image_path, cv::IMREAD_UNCHANGED); // 单图测试入口直接从文件读取：不走摄像头/图像线程，避免影响整车主流程
    if(src.empty())
    {
        return false;
    }
    if(original_size != nullptr)
    {
        *original_size = src.size(); // 原图尺寸记录：用于终端打印，方便核对测试图片是否按预期读入
    }

    cv::Mat bgr;
    if(src.channels() == 1)
    {
        cv::cvtColor(src, bgr, cv::COLOR_GRAY2BGR); // 灰度测试图补成 BGR 三通道：保持与板端 NCNN 入口的 3 通道输入要求一致
    }
    else if(src.channels() == 4)
    {
        cv::cvtColor(src, bgr, cv::COLOR_BGRA2BGR); // 带透明通道图片去掉 alpha：避免推理前因通道数不匹配失败
    }
    else if(src.channels() == 3)
    {
        bgr = src;
    }
    else
    {
        return false;
    }

    cv::resize(bgr, *roi_input, cv::Size(48, 48), 0, 0, cv::INTER_LINEAR); // 单图测试统一压到 48x48：与实车 ROI 裁剪后送入 NCNN 的输入尺寸保持一致
    return !roi_input->empty();
}

static int run_single_image_infer_main(int argc, char** argv)
{
    const char* image_path = nullptr; // 单图推理图片路径：命令行 `--infer-image` 传入
    const char* model_path = nullptr; // 模型 param 路径：命令行 `--model` 传入，未传时走默认部署路径

    for(int i = 1; i < argc; ++i)
    {
        if(std::strcmp(argv[i], "--infer-image") == 0)
        {
            if(i + 1 >= argc)
            {
                printf("参数错误：--infer-image 后面缺少图片路径\n");
                print_cli_usage_main();
                return 1;
            }
            image_path = argv[++i];
        }
        else if(std::strcmp(argv[i], "--model") == 0)
        {
            if(i + 1 >= argc)
            {
                printf("参数错误：--model 后面缺少模型路径\n");
                print_cli_usage_main();
                return 1;
            }
            model_path = argv[++i];
        }
        else if(std::strcmp(argv[i], "--help") == 0 || std::strcmp(argv[i], "-h") == 0)
        {
            print_cli_usage_main();
            return 0;
        }
        else
        {
            printf("未知参数：%s\n", argv[i]);
            print_cli_usage_main();
            return 1;
        }
    }

    if(image_path == nullptr)
    {
        return -1; // 未进入单图模式：继续走实车主流程
    }

    bool ncnn_ready = false;
    if(model_path != nullptr)
    {
        ncnn_ready = ncnn_init(model_path);
    }
    else if(ncnn_init("/home/root/model_ncnn.param"))
    {
        model_path = "/home/root/model_ncnn.param";
        ncnn_ready = true;
    }
    else if(ncnn_init("model_ncnn.param"))
    {
        model_path = "model_ncnn.param";
        ncnn_ready = true;
    }

    if(!ncnn_ready)
    {
        printf("单图推理失败：模型初始化失败\n");
        return 1;
    }

    cv::Mat roi_input;
    cv::Size raw_size(0, 0); // 原图尺寸：仅用于终端输出，帮助确认当前测试图像是否读取正确
    if(!load_test_image_as_roi_input_main(image_path, &roi_input, &raw_size))
    {
        printf("单图推理失败：读取或预处理图片失败 -> %s\n", image_path);
        return 1;
    }

    int big = -1;
    int small = -1;             // 小类索引：用于终端输出和核对标签顺序
    const char* name = nullptr; // 小类英文标签：后面统一转中文显示，便于现场看结果
    const auto infer_begin_time = std::chrono::steady_clock::now();
    const bool infer_ok = ncnn_infer_roi_ex(roi_input, &big, &small, &name);
    const auto infer_end_time = std::chrono::steady_clock::now();
    const double infer_time_ms = std::chrono::duration<double, std::milli>(infer_end_time - infer_begin_time).count(); // 单图 NCNN 前向耗时（毫秒）
    if(!infer_ok)
    {
        printf("单图推理失败：NCNN 前向执行失败，耗时=%.3f ms\n", infer_time_ms);
        return 1;
    }

    const float conf = ncnn_last_confidence();                            // 单图推理置信度（0~1）：和实车运行时判定阈值同口径
    const bool big3_model = is_big3_model_main();                        // 当前部署模型是否为三大类：用于切换终端打印口径，和现在的 labels 文件保持一致
    const int mapped_task_mode = (conf >= 0.8f) ? task_mode_from_big_class_main(big) : 0; // 单图测试沿用实车 80%% 生效阈值，方便判断这张图上车后是否会真正触发动作
    printf("\n[单图推理] 图片=%s\n", image_path);
    printf("[单图推理] 模型=%s\n", model_path);
    printf("[单图推理] 原图尺寸=%dx%d, 输入尺寸=%dx%d\n", raw_size.width, raw_size.height, roi_input.cols, roi_input.rows);
    if(big3_model)
    {
        printf("[单图推理] 三大类=%s(%d), 标签=%s, 置信度=%.1f%%, 耗时=%.3f ms\n",
               big_class_to_cn_main(big),
               big,
               small_class_to_cn_main(name),
               conf * 100.0f,
               infer_time_ms);
    }
    else
    {
        printf("[单图推理] 小类=%s(%d), 大类=%s(%d), 置信度=%.1f%%, 耗时=%.3f ms\n",
               small_class_to_cn_main(name),
               small,
               big_class_to_cn_main(big),
               big,
               conf * 100.0f,
               infer_time_ms);
    }
    printf("[单图推理] 判定=%s, 动作=%s\n",
           (conf >= 0.8f) ? "达到阈值，会置标志位" : "低于阈值，不会触发动作",
           task_mode_to_cn_main(mapped_task_mode));
    return 0;
}
#endif

int main(int argc, char** argv) 
{
#if defined(USE_NCNN_INFER) && CLASSIFY_INFER_ENABLE
    const int cli_result = run_single_image_infer_main(argc, argv); // 命令行单图推理优先处理：便于不启动摄像头/电机，直接验证部署到板端的 NCNN 模型
    if(cli_result != -1)
    {
        return cli_result;
    }
#else
    if(argc >= 2)
    {
        printf("当前程序已临时关闭分类推理，无法使用单图推理参数\n");
        return 1;
    }
#endif

    std::signal(SIGTERM, request_runtime_shutdown_main); // 服务 stop 默认发 SIGTERM：在主循环里走统一安全停机收尾
    std::signal(SIGINT, request_runtime_shutdown_main);  // 终端手动 Ctrl+C 也复用同一套安全停机流程

    threads_init();
#if defined(USE_NCNN_INFER) && CLASSIFY_INFER_ENABLE
    bool ncnn_ready = false;
    // 目标板部署默认放在 /home/root，失败时再回退到相对路径便于本地调试
    if(ncnn_init("/home/root/model_ncnn.param") || ncnn_init("model_ncnn.param"))
    {
        ncnn_ready = true;
    }
    if(!ncnn_ready)
    {
        // printf("ncnn_init failed, infer disabled\n");
    }
#endif
    while(1)
    {
           if(g_runtime_shutdown_requested)
           {
               break; // 登录自动 stop 或手动 Ctrl+C 后尽快跳出主循环，交给统一安全停机函数收尾
           }
           // 正常模式：循迹主流程入口（已接入误差与电机输出）
           process_track_and_control();

           if(g_runtime_shutdown_requested)
           {
               break; // 若退出请求发生在图像主链这一轮里，则不再继续推理/打印链，直接进入安全收尾
           }

#if defined(USE_NCNN_INFER) && CLASSIFY_INFER_ENABLE
           if(!ncnn_ready)
           {
               system_delay_ms(10);
               continue;
           }
           static uint32_t infer_seq = 0;
           static uint32_t wait_tick = 0;
           static uint32_t infer_fail_count = 0;
           static int last_print_big_class = -999;       // 最近一次已打印的大类编号：用于“结果未变化就不重复刷屏”
           static int last_print_small_class = -999;     // 最近一次已打印的小类编号：用于区分同一大类下的小类变化
           static int last_print_task_mode = -999;       // 最近一次已打印的任务动作：便于观察分类结果是否改变整车动作
           static uint8_t last_print_infer_done = 0xFF;  // 最近一次已打印的生效状态：区分“同类但置信度未达标”和“同类且已生效”
           cv::Mat roi64;
           const bool infer_ready = get_red_roi_for_cls(roi64); // 当前仅保留实车主链的“红块触发 ROI 分类”，ROI 默认 48x48
           if(!infer_ready && (++wait_tick % 200) == 0)
           {
               // printf("[推理] 未触发: 等待红块阈值触发 lock=%d done=%d\n", g_infer_lock, g_infer_done);
           }

           if(infer_ready)
           {
               infer_seq++;
               int big = -1;
               int small = -1;                                      // 小类编号：当前主要用于调试输出，方便核对细分类别
               const char* name = nullptr;                          // 小类名称字符串：由 NCNN 推理接口返回，空指针时后面会转成“未知小类”
               const auto infer_begin_time = std::chrono::steady_clock::now(); // 推理起始时间点：用于统计单次 NCNN 前向耗时
               if(ncnn_infer_roi_ex(roi64, &big, &small, &name))
               {
                   const auto infer_end_time = std::chrono::steady_clock::now(); // 推理结束时间点：和开始时间一起计算单次耗时
                   const double infer_time_ms = std::chrono::duration<double, std::milli>(infer_end_time - infer_begin_time).count(); // 单次推理耗时（毫秒）
	                   const float conf = ncnn_last_confidence();   // 读取本次推理置信度（0~1）
	                   const bool big3_model = is_big3_model_main(); // 当前部署模型是否为三大类：决定终端打印显示“三大类”还是“小类+大类”
	                   update_big_class_flags(big, conf);           // 仅 conf>=阈值 时才会置分类标志 + g_infer_done
	
	                   const int mapped_task_mode = g_infer_done ? task_mode_from_big_class_main(big) : 0; // 只有高置信度有效结果才映射成动作，避免终端显示和整车实际动作不一致
	                   const bool result_changed =
	                       (big != last_print_big_class) ||
	                       (small != last_print_small_class) ||
	                       (mapped_task_mode != last_print_task_mode) ||
	                       (g_infer_done != last_print_infer_done); // 只在“分类类别/是否生效/对应动作”变化时打印，避免同结果连续刷屏
	
	                   if(result_changed)
	                   {
#if CLASSIFY_RUNTIME_PRINT_ENABLE
	                       const char* small_name = small_class_to_cn_main(name);                // 小类名称统一转中文：终端直接显示具体类别，方便你现场核对识别结果
	                       const char* decision = g_infer_done ? "有效，已置标志位" : "低于阈值，未响应"; // 推理结果是否真正参与整车任务决策
	                       printf("\n[推理-%u] 开始推理\n", infer_seq);
                       if(big3_model)
                       {
                           printf("[推理-%u] 结果：三大类=%s(%d)，标签=%s，置信度=%.1f%%，耗时=%.3f ms，判定=%s，动作=%s，ROI=%dx%d\n",
                                  infer_seq,
                                  big_class_to_cn_main(big),
                                  big,
                                  small_name,
                                  conf * 100.0f,
                                  infer_time_ms,
                                  decision,
                                  task_mode_to_cn_main(mapped_task_mode),
                                  roi64.cols,
                                  roi64.rows);
                       }
                       else
                       {
                           printf("[推理-%u] 结果：小类=%s(%d)，大类=%s(%d)，置信度=%.1f%%，耗时=%.3f ms，判定=%s，动作=%s，ROI=%dx%d\n",
                                  infer_seq,
                                  small_name,
                                  small,
                                  big_class_to_cn_main(big),
                                  big,
                                  conf * 100.0f,
                                  infer_time_ms,
                                  decision,
                                  task_mode_to_cn_main(mapped_task_mode),
                                  roi64.cols,
	                                  roi64.rows);
	                       }
#else
	                       (void)big3_model;     // 关闭实车终端打印时仍保留上面的状态计算，确保推理和置标志位逻辑不变
	                       (void)infer_time_ms;  // 推理耗时只服务打印，屏蔽输出时避免未使用变量警告
	                       (void)name;
#endif
	
	                       last_print_big_class = big;
	                       last_print_small_class = small;
	                       last_print_task_mode = mapped_task_mode;
	                       last_print_infer_done = g_infer_done;
                   }
               }
               else
               {
                   const auto infer_end_time = std::chrono::steady_clock::now(); // 推理失败同样记录耗时：便于区分是模型前向失败还是前置 ROI 有问题
	                   const double infer_time_ms = std::chrono::duration<double, std::milli>(infer_end_time - infer_begin_time).count(); // 失败时的耗时（毫秒）
	                   infer_fail_count++;
	                   if(infer_fail_count <= 5 || (infer_fail_count % 20) == 0)
	                   {
#if CLASSIFY_RUNTIME_PRINT_ENABLE
	                       printf("[推理-%u] 推理失败：累计失败=%u，ROI=%dx%d，类型=%d，耗时=%.3f ms\n",
	                              infer_seq, infer_fail_count, roi64.cols, roi64.rows, roi64.type(), infer_time_ms);
#else
	                       (void)infer_time_ms; // 关闭实车终端打印时只累计失败次数，不输出失败日志
#endif
	                   }
	               }
           }
#endif

        //system_delay_ms(100);
    }
    perform_runtime_shutdown();
    return 0;
}
