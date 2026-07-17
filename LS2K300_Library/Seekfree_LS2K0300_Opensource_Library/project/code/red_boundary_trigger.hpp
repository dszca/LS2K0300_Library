#pragma once

#include <opencv2/core.hpp>

struct RedBoundaryScanConfig
{
    int x_min;
    int x_max;
    int start_y;
    int min_y;
    int red_r_min;
    int red_g_max;
    int red_b_max;
    int max_points;
    int min_closed_points;
};

struct RedBoundaryContour
{
    bool valid;
    bool closed;
    int point_count;
    int min_x;
    int max_x;
    int min_y;
    int max_y;
    int column_count;
    int x[512];
    int y[512];
};

static inline int red_boundary_clip(int value, int low, int high)
{
    return value < low ? low : (value > high ? high : value);
}

static inline bool red_boundary_is_rgb_red(const cv::Mat& image,
                                           int x,
                                           int y,
                                           const RedBoundaryScanConfig& cfg)
{
    if(image.empty() || x < 0 || x >= image.cols || y < 0 || y >= image.rows)
    {
        return false;
    }

    const cv::Vec3b& pixel = image.at<cv::Vec3b>(y, x);
    return pixel[2] >= cfg.red_r_min &&
           pixel[1] <= cfg.red_g_max &&
           pixel[0] <= cfg.red_b_max;
}

static inline bool red_boundary_is_outer_pixel(const cv::Mat& image,
                                                int x,
                                                int y,
                                                const RedBoundaryScanConfig& cfg)
{
    static constexpr int kDx[8] = {1, 1, 0, -1, -1, -1, 0, 1};
    static constexpr int kDy[8] = {0, 1, 1, 1, 0, -1, -1, -1};
    if(!red_boundary_is_rgb_red(image, x, y, cfg))
    {
        return false;
    }

    for(int dir = 0; dir < 8; ++dir)
    {
        if(!red_boundary_is_rgb_red(image, x + kDx[dir], y + kDy[dir], cfg))
        {
            return true;
        }
    }
    return false;
}

static inline int red_boundary_direction_index(int from_x, int from_y, int to_x, int to_y)
{
    static constexpr int kDx[8] = {1, 1, 0, -1, -1, -1, 0, 1};
    static constexpr int kDy[8] = {0, 1, 1, 1, 0, -1, -1, -1};
    for(int dir = 0; dir < 8; ++dir)
    {
        if(to_x - from_x == kDx[dir] && to_y - from_y == kDy[dir])
        {
            return dir;
        }
    }
    return -1;
}

static inline bool find_first_red_component_boundary_bgr(const cv::Mat& src_bgr,
                                                          const RedBoundaryScanConfig& cfg,
                                                          RedBoundaryContour* contour,
                                                          const cv::Mat* skipped_boundary = nullptr)
{
    static constexpr int kDx[8] = {1, 1, 0, -1, -1, -1, 0, 1};
    static constexpr int kDy[8] = {0, 1, 1, 1, 0, -1, -1, -1};
    if(contour == nullptr)
    {
        return false;
    }

    *contour = {};
    if(src_bgr.empty() || src_bgr.cols <= 2 || src_bgr.rows <= 2)
    {
        return false;
    }

    const int x0 = red_boundary_clip(cfg.x_min, 0, src_bgr.cols - 1);
    const int x1 = red_boundary_clip(cfg.x_max, x0, src_bgr.cols - 1);
    const int y0 = red_boundary_clip(cfg.start_y, 0, src_bgr.rows - 1);
    const int y1 = red_boundary_clip(cfg.min_y, 0, y0);
    const bool skip_enabled = skipped_boundary != nullptr &&
                              skipped_boundary->type() == CV_8UC1 &&
                              skipped_boundary->rows == src_bgr.rows &&
                              skipped_boundary->cols == src_bgr.cols;
    int seed_x = -1;
    int seed_y = -1;
    int back_x = -1;
    int back_y = -1;

    // 先扫最近行，保证目标板内较高的红色图案不会抢在地面红块前成为候选。
    for(int y = y0; y >= y1 && seed_x < 0; --y)
    {
        for(int x = x0; x <= x1; ++x)
        {
            if(skip_enabled && skipped_boundary->at<uint8_t>(y, x) != 0)
            {
                continue;
            }
            if(!red_boundary_is_outer_pixel(src_bgr, x, y, cfg))
            {
                continue;
            }

            for(int dir = 0; dir < 8; ++dir)
            {
                if(!red_boundary_is_rgb_red(src_bgr, x + kDx[dir], y + kDy[dir], cfg))
                {
                    seed_x = x;
                    seed_y = y;
                    back_x = x + kDx[dir];
                    back_y = y + kDy[dir];
                    break;
                }
            }
            if(seed_x >= 0)
            {
                break;
            }
        }
    }

    if(seed_x < 0)
    {
        return false;
    }

    const int max_points = red_boundary_clip(cfg.max_points, 1, 512);
    const int min_closed_points = cfg.min_closed_points > 1 ? cfg.min_closed_points : 1;
    int point_x = seed_x;
    int point_y = seed_y;
    for(int count = 0; count < max_points; ++count)
    {
        contour->x[count] = point_x;
        contour->y[count] = point_y;
        contour->point_count = count + 1;

        const int back_dir = red_boundary_direction_index(point_x, point_y, back_x, back_y);
        if(back_dir < 0)
        {
            return false;
        }

        int next_dir = -1;
        for(int step = 1; step <= 8; ++step)
        {
            const int dir = (back_dir + step) % 8;
            if(red_boundary_is_rgb_red(src_bgr, point_x + kDx[dir], point_y + kDy[dir], cfg))
            {
                next_dir = dir;
                back_x = point_x + kDx[(dir + 7) % 8];
                back_y = point_y + kDy[(dir + 7) % 8];
                break;
            }
        }

        if(next_dir < 0)
        {
            return false;
        }

        point_x += kDx[next_dir];
        point_y += kDy[next_dir];
        if(contour->point_count >= min_closed_points && point_x == seed_x && point_y == seed_y)
        {
            contour->closed = true;
            break;
        }
    }

    if(!contour->closed)
    {
        return false;
    }

    contour->min_x = contour->max_x = contour->x[0];
    contour->min_y = contour->max_y = contour->y[0];
    for(int i = 0; i < contour->point_count; ++i)
    {
        if(contour->x[i] < contour->min_x) contour->min_x = contour->x[i];
        if(contour->x[i] > contour->max_x) contour->max_x = contour->x[i];
        if(contour->y[i] < contour->min_y) contour->min_y = contour->y[i];
        if(contour->y[i] > contour->max_y) contour->max_y = contour->y[i];
    }

    contour->column_count = contour->max_x - contour->min_x + 1;
    contour->valid = contour->column_count > 0;
    return contour->valid;
}
