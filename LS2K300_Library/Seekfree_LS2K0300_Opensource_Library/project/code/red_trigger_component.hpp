#pragma once

#include <cmath>

static inline bool is_red_pixel_dominant_bgr(int b,
                                             int g,
                                             int r,
                                             int red_r_min,
                                             int red_dominance_min,
                                             int red_percent_min)
{
    const int max_gb = (g > b) ? g : b;
    const int sum = r + g + b;
    if(r < red_r_min || sum <= 0)
    {
        return false;
    }
    return (r - max_gb >= red_dominance_min) &&
           (r * 100 >= sum * red_percent_min);
}

static inline bool is_red_pixel_highlight_bgr(int b,
                                              int g,
                                              int r,
                                              int highlight_r_min,
                                              int highlight_gb_min,
                                              int highlight_r_margin_min)
{
    return (r >= highlight_r_min) &&
           (g >= highlight_gb_min) &&
           (b >= highlight_gb_min) &&
           (r >= g + highlight_r_margin_min) &&
           (r >= b + highlight_r_margin_min);
}

static inline bool is_red_pixel_candidate_bgr(int b,
                                              int g,
                                              int r,
                                              int red_r_min,
                                              int red_dominance_min,
                                              int red_percent_min,
                                              int highlight_r_min,
                                              int highlight_gb_min,
                                              int highlight_r_margin_min)
{
    return is_red_pixel_dominant_bgr(b, g, r, red_r_min, red_dominance_min, red_percent_min) ||
           is_red_pixel_highlight_bgr(b, g, r, highlight_r_min, highlight_gb_min, highlight_r_margin_min);
}

struct RedBottomEdgePoint
{
    int x;
    int y;
};

struct RedBottomEdgeGroup
{
    bool valid;
    int start_idx;
    int end_idx;
    int point_count;
};

static inline RedBottomEdgeGroup select_red_bottom_edge_group(const RedBottomEdgePoint* points,
                                                              int point_count,
                                                              int scan_x_step)
{
    RedBottomEdgeGroup best = {false, 0, -1, 0};
    if(points == nullptr || point_count <= 0)
    {
        return best;
    }

    const int continuous_step = (scan_x_step > 1) ? scan_x_step : 1;
    int group_start = 0;
    for(int i = 1; i <= point_count; i++)
    {
        const bool end_of_points = (i >= point_count);
        const bool continuous = !end_of_points && ((points[i].x - points[i - 1].x) == continuous_step);
        if(continuous)
        {
            continue;
        }

        const int group_end = i - 1;
        const int group_point_count = group_end - group_start + 1;
        if(!best.valid || group_point_count > best.point_count)
        {
            best.valid = true;
            best.start_idx = group_start;
            best.end_idx = group_end;
            best.point_count = group_point_count;
        }

        if(!end_of_points)
        {
            group_start = i;
        }
    }

    return best;
}

struct RedTriggerComponent
{
    bool valid;    // 是否找到满足“红块上沿跳变点附近为红色”的候选红块
    int minx;      // 有效红色跳变点最小 x（像素，坐标系由当前扫描图决定）
    int miny;      // 有效红色跳变点最小 y（像素，坐标系由当前扫描图决定）
    int maxx;      // 有效红色跳变点最大 x（像素，坐标系由当前扫描图决定）
    int maxy;      // 有效红色跳变点最大 y（像素，坐标系由当前扫描图决定）
    int first_y;   // 从左到右第一个有效红块上沿点 y（像素，坐标系由当前扫描图决定）：用于计算上沿斜率
    int last_y;    // 从左到右最后一个有效红块上沿点 y（像素，坐标系由当前扫描图决定）：用于计算上沿斜率
    int lower_first_y; // 从左到右第一个原始红块下沿/白黑跳变点 y：只用于彩图传蓝线调试
    int lower_last_y;  // 从左到右最后一个原始红块下沿/白黑跳变点 y：只用于彩图传蓝线调试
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
    scaled.lower_first_y = src.lower_first_y * 2;
    scaled.lower_last_y = src.lower_last_y * 2;
    scaled.center_x = src.center_x * 2;
    scaled.center_y = src.center_y * 2;
    return scaled;
}

struct RedUpperEdgeLine
{
    bool valid;
    float left_x;
    float left_y;
    float right_x;
    float right_y;
};

static inline RedUpperEdgeLine make_red_upper_edge_line(const RedTriggerComponent& trigger_comp)
{
    RedUpperEdgeLine line = {false, 0.0f, 0.0f, 0.0f, 0.0f};
    if(!trigger_comp.valid || trigger_comp.maxx <= trigger_comp.minx)
    {
        return line;
    }

    line.valid = true;
    line.left_x = (float)trigger_comp.minx;
    line.left_y = (float)trigger_comp.first_y;
    line.right_x = (float)trigger_comp.maxx;
    line.right_y = (float)trigger_comp.last_y;
    return line;
}

struct RedLowerEdgeLine
{
    bool valid;
    float left_x;
    float left_y;
    float right_x;
    float right_y;
};

static inline RedLowerEdgeLine make_red_lower_edge_line(const RedTriggerComponent& trigger_comp)
{
    RedLowerEdgeLine line = {false, 0.0f, 0.0f, 0.0f, 0.0f};
    if(!trigger_comp.valid || trigger_comp.maxx <= trigger_comp.minx ||
       trigger_comp.lower_first_y < 0 || trigger_comp.lower_last_y < 0)
    {
        return line;
    }

    line.valid = true;
    line.left_x = (float)trigger_comp.minx;
    line.left_y = (float)trigger_comp.lower_first_y;
    line.right_x = (float)trigger_comp.maxx;
    line.right_y = (float)trigger_comp.lower_last_y;
    return line;
}

struct RedRoiCorners
{
    bool valid;
    float top_left_x;
    float top_left_y;
    float top_right_x;
    float top_right_y;
    float bottom_right_x;
    float bottom_right_y;
    float bottom_left_x;
    float bottom_left_y;
};

static inline RedRoiCorners make_red_roi_corners(const RedTriggerComponent& trigger_comp,
                                                 int roi_w,
                                                 int roi_h,
                                                 int roi_bottom_margin,
                                                 float roi_center_x_offset = 0.0f)
{
    RedRoiCorners corners = {false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    if(!trigger_comp.valid || roi_w <= 1 || roi_h <= 1)
    {
        return corners;
    }

    const float edge_left_x = (float)trigger_comp.minx;
    const float edge_left_y = (float)trigger_comp.first_y;
    const float edge_right_x = (float)trigger_comp.maxx;
    const float edge_right_y = (float)trigger_comp.last_y;
    const float edge_dx = edge_right_x - edge_left_x;
    const float edge_dy = edge_right_y - edge_left_y;
    const float edge_len = std::sqrt(edge_dx * edge_dx + edge_dy * edge_dy);
    if(edge_len < 1.0f)
    {
        return corners;
    }

    const float ux = edge_dx / edge_len;
    const float uy = edge_dy / edge_len;
    float nx = -uy;
    float ny = ux;
    if(ny > 0.0f)
    {
        nx = -nx;
        ny = -ny;
    }

    const float edge_mid_x = (edge_left_x + edge_right_x) * 0.5f + roi_center_x_offset;
    const float edge_mid_y = (edge_left_y + edge_right_y) * 0.5f;
    const float bottom_mid_x = edge_mid_x + nx * (float)roi_bottom_margin;
    const float bottom_mid_y = edge_mid_y + ny * (float)roi_bottom_margin;
    const float half_w = ((float)roi_w - 1.0f) * 0.5f;
    const float roi_span_h = (float)roi_h - 1.0f;

    corners.valid = true;
    corners.top_left_x = bottom_mid_x - ux * half_w + nx * roi_span_h;
    corners.top_left_y = bottom_mid_y - uy * half_w + ny * roi_span_h;
    corners.top_right_x = bottom_mid_x + ux * half_w + nx * roi_span_h;
    corners.top_right_y = bottom_mid_y + uy * half_w + ny * roi_span_h;
    corners.bottom_right_x = bottom_mid_x + ux * half_w;
    corners.bottom_right_y = bottom_mid_y + uy * half_w;
    corners.bottom_left_x = bottom_mid_x - ux * half_w;
    corners.bottom_left_y = bottom_mid_y - uy * half_w;
    return corners;
}
