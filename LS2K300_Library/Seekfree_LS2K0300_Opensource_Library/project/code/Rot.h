#ifndef __ROT_H_
#define __ROT_H_
#include <stdint.h> // 标准整型定义：给 Rot.c 单独编译时提供 uint8_t 基础类型

#ifndef _zf_common_typedef_h_
typedef uint8_t uint8; // 若未先包含逐飞类型头，则在 Rot 模块内补一个最小 uint8 别名，保证只改 Rot 文件也能编译
#endif

#ifdef __cplusplus
extern "C" {
#endif

float Xrot_point(uint8 x,uint8 y);
float Yrot_point(uint8 x, uint8 y);
float inv_rot_x(float x, float y);
float inv_rot_y(float x, float y);
float XShowRotimg(uint8 x,uint8 y);
float YShowRotimg(uint8 x,uint8 y);

#ifdef __cplusplus
}
#endif

#endif
