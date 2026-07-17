#pragma once

#include <cmath>

static inline bool is_red_pixel_basic_bgr(int b,
                                          int g,
                                          int r,
                                          int red_r_min,
                                          int red_g_max,
                                          int red_b_max)
{
    return (r >= red_r_min) && (g <= red_g_max) && (b <= red_b_max);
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
                                              int red_g_max,
                                              int red_b_max)
{
    return is_red_pixel_basic_bgr(b, g, r, red_r_min, red_g_max, red_b_max);
}

static inline bool is_red_pixel_hsv_bgr(int b,
                                        int g,
                                        int r,
                                        int red_h_low_max,
                                        int red_h_high_min,
                                        int red_s_min,
                                        int red_v_min)
{
    const int max_bg = (b > g) ? b : g;
    const int max_c = (max_bg > r) ? max_bg : r;
    const int min_bg = (b < g) ? b : g;
    const int min_c = (min_bg < r) ? min_bg : r;
    const int delta = max_c - min_c;
    if(max_c < red_v_min || max_c <= 0)
    {
        return false;
    }

    const float saturation = (float)delta * 255.0f / (float)max_c;
    if(saturation < (float)red_s_min || delta <= 0)
    {
        return false;
    }

    float hue_deg = 0.0f;
    if(max_c == r)
    {
        hue_deg = 60.0f * (float)(g - b) / (float)delta;
        if(hue_deg < 0.0f)
        {
            hue_deg += 360.0f;
        }
    }
    else if(max_c == g)
    {
        hue_deg = 60.0f * (float)(b - r) / (float)delta + 120.0f;
    }
    else
    {
        hue_deg = 60.0f * (float)(r - g) / (float)delta + 240.0f;
    }

    const float hue_180 = hue_deg * 0.5f;
    return hue_180 <= (float)red_h_low_max || hue_180 >= (float)red_h_high_min;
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

struct RedColumnEnvelopeRun
{
    bool valid;
    int start_idx;
    int end_idx;
    int point_count;
};

struct RedEdgeLineFit
{
    bool valid;
    int first_x;
    int last_x;
    int first_y;
    int last_y;
    int min_y;
    int max_y;
    int center_x;
    int center_y;
    int point_count;
};

static inline RedEdgeLineFit fit_red_edge_line_from_points(const int* column_x,
                                                           const int* edge_y,
                                                           int start_idx,
                                                           int end_idx,
                                                           int min_points,
                                                           int image_rows)
{
    RedEdgeLineFit fit = {false, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    if(column_x == nullptr || edge_y == nullptr || start_idx < 0 || end_idx < start_idx)
    {
        return fit;
    }

    const int point_count = end_idx - start_idx + 1;
    const int safe_min_points = (min_points > 1) ? min_points : 1;
    if(point_count < safe_min_points)
    {
        return fit;
    }

    double sum_x = 0.0;
    double sum_y = 0.0;
    double sum_x2 = 0.0;
    double sum_xy = 0.0;
    for(int i = start_idx; i <= end_idx; i++)
    {
        const double x = (double)column_x[i];
        const double y = (double)edge_y[i];
        sum_x += x;
        sum_y += y;
        sum_x2 += x * x;
        sum_xy += x * y;
    }

    const double denom = (double)point_count * sum_x2 - sum_x * sum_x;
    double slope = 0.0;
    double intercept = sum_y / (double)point_count;
    if(std::fabs(denom) > 0.0001)
    {
        slope = ((double)point_count * sum_xy - sum_x * sum_y) / denom;
        intercept = (sum_y - slope * sum_x) / (double)point_count;
    }

    const int row_max = (image_rows > 0) ? (image_rows - 1) : 0;
    const int first_x = column_x[start_idx];
    const int last_x = column_x[end_idx];
    int first_y = (int)(slope * (double)first_x + intercept + 0.5);
    int last_y = (int)(slope * (double)last_x + intercept + 0.5);
    if(first_y < 0) first_y = 0;
    if(first_y > row_max) first_y = row_max;
    if(last_y < 0) last_y = 0;
    if(last_y > row_max) last_y = row_max;

    fit.valid = true;
    fit.first_x = first_x;
    fit.last_x = last_x;
    fit.first_y = first_y;
    fit.last_y = last_y;
    fit.min_y = first_y < last_y ? first_y : last_y;
    fit.max_y = first_y > last_y ? first_y : last_y;
    fit.center_x = (first_x + last_x) / 2;
    fit.center_y = (int)(sum_y / (double)point_count + 0.5);
    fit.point_count = point_count;
    return fit;
}

static inline RedColumnEnvelopeRun select_red_lower_envelope_run(const int* column_x,
                                                                 const int* lower_y,
                                                                 int point_count,
                                                                 int min_points,
                                                                 int max_y_jump)
{
    RedColumnEnvelopeRun best = {false, 0, -1, 0};
    if(column_x == nullptr || lower_y == nullptr || point_count <= 0)
    {
        return best;
    }

    const int safe_min_points = (min_points > 1) ? min_points : 1;
    const int safe_max_y_jump = (max_y_jump > 0) ? max_y_jump : 0;
    int run_start = 0;
    int best_score = -2147483647;
    for(int i = 1; i <= point_count; i++)
    {
        const bool end_run = (i == point_count) ||
                             (column_x[i] != column_x[i - 1] + 1) ||
                             (std::abs(lower_y[i] - lower_y[i - 1]) > safe_max_y_jump);
        if(!end_run)
        {
            continue;
        }

        const int run_end = i - 1;
        const int run_count = run_end - run_start + 1;
        if(run_count >= safe_min_points)
        {
            int sum_y = 0;
            for(int j = run_start; j <= run_end; j++)
            {
                sum_y += lower_y[j];
            }
            const int avg_y = sum_y / run_count;
            const int span_x = column_x[run_end] - column_x[run_start] + 1;
            const int score = run_count * 8 + avg_y * 2 + span_x;
            if(!best.valid || score > best_score)
            {
                best.valid = true;
                best.start_idx = run_start;
                best.end_idx = run_end;
                best.point_count = run_count;
                best_score = score;
            }
        }
        run_start = i;
    }

    return best;
}

static inline RedColumnEnvelopeRun select_red_upper_envelope_run(const int* column_x,
                                                                 const int* upper_y,
                                                                 int point_count,
                                                                 int min_points,
                                                                 int max_y_jump)
{
    RedColumnEnvelopeRun best = {false, 0, -1, 0};
    if(column_x == nullptr || upper_y == nullptr || point_count <= 0)
    {
        return best;
    }

    const int safe_min_points = (min_points > 1) ? min_points : 1;
    const int safe_max_y_jump = (max_y_jump > 0) ? max_y_jump : 0;
    int run_start = 0;
    int best_score = -2147483647;
    for(int i = 1; i <= point_count; i++)
    {
        const bool end_run = (i == point_count) ||
                             (column_x[i] != column_x[i - 1] + 1) ||
                             (std::abs(upper_y[i] - upper_y[i - 1]) > safe_max_y_jump);
        if(!end_run)
        {
            continue;
        }

        const int run_end = i - 1;
        const int run_count = run_end - run_start + 1;
        if(run_count >= safe_min_points)
        {
            int sum_y = 0;
            for(int j = run_start; j <= run_end; j++)
            {
                sum_y += upper_y[j];
            }
            const int avg_y = sum_y / run_count;
            const int span_x = column_x[run_end] - column_x[run_start] + 1;
            const int score = run_count * 8 - avg_y * 2 + span_x;
            if(!best.valid || score > best_score)
            {
                best.valid = true;
                best.start_idx = run_start;
                best.end_idx = run_end;
                best.point_count = run_count;
                best_score = score;
            }
        }
        run_start = i;
    }

    return best;
}

static inline RedColumnEnvelopeRun select_red_seeded_top_envelope_run(const int* column_x,
                                                                        const int* upper_y,
                                                                        const int* lower_y,
                                                                        int point_count,
                                                                        int min_points,
                                                                        int max_y_jump)
{
    RedColumnEnvelopeRun best = {false, 0, -1, 0};
    if(column_x == nullptr || upper_y == nullptr || lower_y == nullptr || point_count <= 0)
    {
        return best;
    }

    const int safe_min_points = (min_points > 1) ? min_points : 1;
    const int safe_max_y_jump = (max_y_jump > 0) ? max_y_jump : 0;
    int run_start = 0;
    int best_score = -2147483647;
    for(int i = 1; i <= point_count; i++)
    {
        const bool end_run = (i == point_count) ||
                             (column_x[i] != column_x[i - 1] + 1) ||
                             (std::abs(upper_y[i] - upper_y[i - 1]) > safe_max_y_jump);
        if(!end_run)
        {
            continue;
        }

        const int run_end = i - 1;
        const int run_count = run_end - run_start + 1;
        if(run_count >= safe_min_points)
        {
            int sum_lower_y = 0;
            for(int j = run_start; j <= run_end; j++)
            {
                sum_lower_y += lower_y[j];
            }
            const int average_lower_y = sum_lower_y / run_count;
            const int span_x = column_x[run_end] - column_x[run_start] + 1;
            const int score = run_count * 8 + average_lower_y * 2 + span_x;
            if(!best.valid || score > best_score)
            {
                best.valid = true;
                best.start_idx = run_start;
                best.end_idx = run_end;
                best.point_count = run_count;
                best_score = score;
            }
        }
        run_start = i;
    }

    return best;
}

static inline RedBottomEdgeGroup select_red_bottom_edge_group(const RedBottomEdgePoint* points,
                                                              int point_count,
                                                              int scan_x_step)
{
    (void)scan_x_step;
    RedBottomEdgeGroup best = {false, 0, -1, 0};
    if(points == nullptr || point_count <= 0)
    {
        return best;
    }

    best.valid = true;
    best.start_idx = 0;
    best.end_idx = point_count - 1;
    best.point_count = point_count;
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

static inline RedRoiCorners make_red_roi_corners_scaled_angle(const RedTriggerComponent& trigger_comp,
                                                              int roi_w,
                                                              int roi_h,
                                                              int roi_bottom_margin,
                                                              float angle_scale,
                                                              float angle_scale_min_deg,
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

    float edge_angle = std::atan2(edge_dy, edge_dx);
    const float edge_angle_abs_deg = std::fabs(edge_angle) * 57.2957795f;
    if(angle_scale > 0.0f && edge_angle_abs_deg >= angle_scale_min_deg)
    {
        edge_angle *= angle_scale;
    }

    const float ux = std::cos(edge_angle);
    const float uy = std::sin(edge_angle);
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
