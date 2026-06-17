#pragma once

struct RedTriggerComponent
{
    bool valid;    // 是否找到满足“红块上沿跳变点附近为红色”的候选红块
    int minx;      // 有效红色跳变点最小 x（像素，坐标系由当前扫描图决定）
    int miny;      // 有效红色跳变点最小 y（像素，坐标系由当前扫描图决定）
    int maxx;      // 有效红色跳变点最大 x（像素，坐标系由当前扫描图决定）
    int maxy;      // 有效红色跳变点最大 y（像素，坐标系由当前扫描图决定）
    int first_y;   // 从左到右第一个有效红块上沿点 y（像素，坐标系由当前扫描图决定）：用于计算上沿斜率
    int last_y;    // 从左到右最后一个有效红块上沿点 y（像素，坐标系由当前扫描图决定）：用于计算上沿斜率
    int area;      // 有效红色跳变列数（单位：列）：沿用旧字段名，避免改动后续 ROI 生成结构
    int center_x;  // 有效红色跳变点中心 x（像素，坐标系由当前扫描图决定）：用于让 ROI 横向跟随红块边界
    int center_y;  // 有效红色跳变点中心 y（像素，坐标系由当前扫描图决定）：当前主要用于调试和后续扩展
};

static inline RedTriggerComponent scale_red_trigger_component_2x(const RedTriggerComponent& src)
{
    RedTriggerComponent scaled = src;
    if(!scaled.valid)
    {
        return scaled;
    }

    scaled.minx = src.minx * 2;
    scaled.miny = src.miny * 2;
    scaled.maxx = src.maxx * 2;
    scaled.maxy = src.maxy * 2;
    scaled.first_y = src.first_y * 2;
    scaled.last_y = src.last_y * 2;
    scaled.center_x = src.center_x * 2;
    scaled.center_y = src.center_y * 2;
    return scaled;
}
