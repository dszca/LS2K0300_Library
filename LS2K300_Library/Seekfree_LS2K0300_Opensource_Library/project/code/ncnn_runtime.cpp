#include "ncnn_runtime.h"

#include <cmath>
#include <cctype>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include <ncnn/net.h>

namespace {
ncnn::Net g_net;
bool g_inited = false;
float g_last_confidence = 0.0f;
int g_last_out_size = 0;
std::vector<std::string> g_labels;
std::vector<std::string> g_fallback_names;
std::string g_param_path;
std::string g_bin_path;

constexpr int kInputWidth = 48;
constexpr int kInputHeight = 48;
constexpr int kInputPixelType = ncnn::Mat::PIXEL_BGR2RGB; // OpenCV 摄像头/图片进入工程时默认是 BGR，训练脚本按 RGB 归一化，这里用 NCNN 原生像素转换一次完成纠正
const float kMeanVals[3] = {123.675f, 116.28f, 103.53f};  // RGB 三通道均值(= ImageNet mean * 255)：需与训练脚本的 Normalize 保持一致
const float kNormVals[3] = {0.01712475f, 0.017507f, 0.01742919f}; // RGB 三通道缩放系数(= 1 / (std * 255))：板端预处理与训练端标准差严格对齐

const int kClassToBig17[] = {
    0, 0, 0, 0, 0,  // weapon
    1, 1, 1, 1, 1, 1, 1, 1,  // supply
    2, 2, 2, 2,  // vehicle
};

std::string trim_copy(const std::string& s)
{
    size_t b = 0;
    while(b < s.size() && std::isspace(static_cast<unsigned char>(s[b])))
    {
        b++;
    }
    size_t e = s.size();
    while(e > b && std::isspace(static_cast<unsigned char>(s[e - 1])))
    {
        e--;
    }
    return s.substr(b, e - b);
}

std::string normalize_label(const std::string& raw)
{
    std::string out;
    bool prev_sep = false;
    for(char c : trim_copy(raw))
    {
        const unsigned char uc = static_cast<unsigned char>(c);
        if(std::isalnum(uc))
        {
            out.push_back(static_cast<char>(std::tolower(uc)));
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

int big_class_from_label(const std::string& raw_label)
{
    const std::string key = normalize_label(raw_label);
    if(key == "weapon" || key == "weapons" ||
       key == "gun" || key == "explosive" || key == "dagger" || key == "baton" || key == "fire_axe")
    {
        return 0;
    }
    if(key == "supply" || key == "supplies" ||
       key == "first_aid" || key == "flashlight" || key == "walkie_talkie" ||
       key == "vest" || key == "binoculars" || key == "helmet" || key == "digit" || key == "letter")
    {
        return 1;
    }
    if(key == "vehicle" || key == "vehicles" ||
       key == "fire_truck" || key == "ambulance" || key == "armored_vehicle" ||
       key == "motorcycle" || key == "bike" || key == "bicycle")
    {
        return 2;
    }
    return -1;
}

std::string dirname_of(const std::string& path)
{
    const size_t pos = path.find_last_of("/\\");
    if(pos == std::string::npos)
    {
        return ".";
    }
    if(pos == 0)
    {
        return "/";
    }
    return path.substr(0, pos);
}

std::string stem_of_param(const std::string& path)
{
    const size_t pos = path.find_last_of("/\\");
    std::string name = (pos == std::string::npos) ? path : path.substr(pos + 1);
    if(name.size() > 6 && name.substr(name.size() - 6) == ".param")
    {
        return name.substr(0, name.size() - 6);
    }
    const size_t dot = name.find_last_of('.');
    if(dot != std::string::npos)
    {
        return name.substr(0, dot);
    }
    return name;
}

std::string derive_bin_path(const std::string& param_path)
{
    if(param_path.size() > 6 && param_path.substr(param_path.size() - 6) == ".param")
    {
        return param_path.substr(0, param_path.size() - 6) + ".bin";
    }
    return param_path + ".bin";
}

bool try_load_labels_file(const std::string& path, std::vector<std::string>* out)
{
    std::ifstream fin(path.c_str());
    if(!fin.is_open())
    {
        return false;
    }
    std::vector<std::string> labels;
    std::string line;
    while(std::getline(fin, line))
    {
        std::string v = trim_copy(line);
        if(v.empty() || v[0] == '#')
        {
            continue;
        }
        labels.push_back(v);
    }
    if(labels.empty())
    {
        return false;
    }
    *out = labels;
    return true;
}

void load_labels_for_param(const std::string& param_path)
{
    g_labels.clear();
    const std::string dir = dirname_of(param_path);
    const std::string stem = stem_of_param(param_path);
    const std::vector<std::string> candidates = {
        param_path + ".labels.txt",
        dir + "/" + stem + ".labels.txt",
        dir + "/labels.txt",
        dir + "/class_names.txt",
    };
    for(const std::string& p : candidates)
    {
        if(try_load_labels_file(p, &g_labels))
        {
            // std::cerr << "NCNN: labels loaded: " << p << " (count=" << g_labels.size() << ")" << std::endl;
            return;
        }
    }
    // std::cerr << "NCNN: labels file not found, small-class name may be unavailable." << std::endl;
}

bool extractor_input(ncnn::Extractor& ex, const ncnn::Mat& input)
{
    const char* input_candidates[] = {"in0", "input", "images", "data"};
    for(const char* name : input_candidates)
    {
        if(ex.input(name, input) == 0)
        {
            return true;
        }
    }
    return false;
}

bool extractor_output(ncnn::Extractor& ex, ncnn::Mat* output)
{
    const char* output_candidates[] = {"out0", "output", "prob", "logits"};
    for(const char* name : output_candidates)
    {
        if(ex.extract(name, *output) == 0)
        {
            return true;
        }
    }
    return false;
}

int total_size(const ncnn::Mat& m)
{
    int n = m.w;
    if(m.h > 1)
    {
        n *= m.h;
    }
    if(m.c > 1)
    {
        n *= m.c;
    }
    return n;
}

float softmax_confidence(const float* logits, int n, int best_idx)
{
    if(n <= 0 || best_idx < 0 || best_idx >= n)
    {
        return 0.0f;
    }
    float mx = logits[0];
    for(int i = 1; i < n; i++)
    {
        if(logits[i] > mx)
        {
            mx = logits[i];
        }
    }
    double sum = 0.0;
    for(int i = 0; i < n; i++)
    {
        sum += std::exp(static_cast<double>(logits[i] - mx));
    }
    if(sum <= 0.0)
    {
        return 0.0f;
    }
    return static_cast<float>(std::exp(static_cast<double>(logits[best_idx] - mx)) / sum);
}

const char* label_name_or_fallback(int idx)
{
    if(idx >= 0 && idx < static_cast<int>(g_labels.size()))
    {
        return g_labels[idx].c_str();
    }
    if(idx < 0)
    {
        return "unknown";
    }
    if(idx >= static_cast<int>(g_fallback_names.size()))
    {
        g_fallback_names.resize(idx + 1);
    }
    if(g_fallback_names[idx].empty())
    {
        g_fallback_names[idx] = "class_" + std::to_string(idx);
    }
    return g_fallback_names[idx].c_str();
}
}

bool ncnn_init(const char* param_path)
{
    g_last_confidence = 0.0f;
    g_last_out_size = 0;
    g_inited = false;
    g_labels.clear();
    g_fallback_names.clear();
    g_net.clear();

    if(!param_path || !param_path[0])
    {
        // std::cerr << "NCNN: empty param path" << std::endl;
        return false;
    }
    g_param_path = param_path;
    g_bin_path = derive_bin_path(g_param_path);
    load_labels_for_param(g_param_path);

    g_net.opt.use_vulkan_compute = false;
    g_net.opt.num_threads = 1;

    if(g_net.load_param(g_param_path.c_str()) != 0)
    {
        // std::cerr << "NCNN: load_param failed: " << g_param_path << std::endl;
        return false;
    }
    if(g_net.load_model(g_bin_path.c_str()) != 0)
    {
        // std::cerr << "NCNN: load_model failed: " << g_bin_path << std::endl;
        return false;
    }

    g_inited = true;
    return true;
}

float ncnn_last_confidence()
{
    return g_last_confidence;
}

const char* ncnn_small_class_name(int idx)
{
    return label_name_or_fallback(idx);
}

int ncnn_small_class_count()
{
    if(!g_labels.empty())
    {
        return static_cast<int>(g_labels.size());
    }
    return g_last_out_size;
}

bool ncnn_infer_roi(const cv::Mat& roi_input, int* out_class)
{
    return ncnn_infer_roi_ex(roi_input, out_class, nullptr, nullptr);
}

bool ncnn_infer_roi_ex(const cv::Mat& roi_input, int* out_big_class, int* out_small_class, const char** out_small_name)
{
    g_last_confidence = 0.0f;
    if(!g_inited)
    {
        return false;
    }
    if(roi_input.empty() || roi_input.rows != kInputHeight || roi_input.cols != kInputWidth || roi_input.type() != CV_8UC3)
    {
        return false;
    }

    cv::Mat resized;
    cv::resize(roi_input, resized, cv::Size(kInputWidth, kInputHeight), 0, 0, cv::INTER_LINEAR);

    ncnn::Mat input = ncnn::Mat::from_pixels(resized.data, kInputPixelType, kInputWidth, kInputHeight);
    input.substract_mean_normalize(kMeanVals, kNormVals);

    ncnn::Extractor ex = g_net.create_extractor();
    if(!extractor_input(ex, input))
    {
        // std::cerr << "NCNN: cannot find input blob name" << std::endl;
        return false;
    }

    ncnn::Mat logits;
    if(!extractor_output(ex, &logits))
    {
        // std::cerr << "NCNN: cannot find output blob name" << std::endl;
        return false;
    }

    const int n = total_size(logits);
    if(n <= 0)
    {
        return false;
    }
    g_last_out_size = n;
    const float* out = reinterpret_cast<const float*>(logits.data);

    int idx = 0;
    float best = out[0];
    for(int i = 1; i < n; i++)
    {
        if(out[i] > best)
        {
            best = out[i];
            idx = i;
        }
    }
    g_last_confidence = softmax_confidence(out, n, idx);

    if(out_small_class)
    {
        *out_small_class = idx;
    }
    if(out_small_name)
    {
        *out_small_name = label_name_or_fallback(idx);
    }

    int big = -1;
    if(!g_labels.empty() && n == static_cast<int>(g_labels.size()))
    {
        big = big_class_from_label(g_labels[idx]);
    }
    else if(n == 3)
    {
        big = idx;
    }
    else if(n == 17 && idx >= 0 && idx < 17)
    {
        big = kClassToBig17[idx];
    }

    if(out_big_class)
    {
        *out_big_class = big;
    }
    return (big >= 0);
}
