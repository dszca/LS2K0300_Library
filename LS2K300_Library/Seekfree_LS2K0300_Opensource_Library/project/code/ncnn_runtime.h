#ifndef NCNN_RUNTIME_H
#define NCNN_RUNTIME_H

#include <opencv2/opencv.hpp>

bool ncnn_init(const char* param_path);
bool ncnn_infer_roi(const cv::Mat& roi_input, int* out_class);
bool ncnn_infer_roi_ex(const cv::Mat& roi_input, int* out_big_class, int* out_small_class, const char** out_small_name);
float ncnn_last_confidence();
const char* ncnn_small_class_name(int idx);
int ncnn_small_class_count();

#endif
