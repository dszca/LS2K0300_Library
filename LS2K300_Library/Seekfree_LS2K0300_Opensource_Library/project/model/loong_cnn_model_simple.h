#ifndef LOONG_CNN_MODEL_SIMPLE_H
#define LOONG_CNN_MODEL_SIMPLE_H

// 新库 zf_common_headfile.hpp 会统一包含该 TFLM 模型头。
// 当前整车项目实际使用 project/code/ncnn_runtime.cpp 的 NCNN 分类链，
// 这里仅提供最小占位数据用于兼容新库公共头，避免引入无关 TFLM 模型。
static const unsigned char loong_cnn_model_simple_tflite[] = {0x00};
static const unsigned int loong_cnn_model_simple_tflite_len = 1;

#endif // LOONG_CNN_MODEL_SIMPLE_H
