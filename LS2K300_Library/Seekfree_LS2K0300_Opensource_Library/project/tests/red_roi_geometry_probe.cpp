#include <cassert>
#include <cstdlib>
#include <cstdio>

#include <opencv2/opencv.hpp>

#include "red_boundary_trigger.hpp"
#include "red_trigger_component.hpp"

static void draw_corners(cv::Mat& image, const RedRoiCorners& corners, const cv::Scalar& color)
{
    if(!corners.valid)
    {
        return;
    }

    const cv::Point points[4] = {
        cv::Point((int)(corners.top_left_x + 0.5f), (int)(corners.top_left_y + 0.5f)),
        cv::Point((int)(corners.top_right_x + 0.5f), (int)(corners.top_right_y + 0.5f)),
        cv::Point((int)(corners.bottom_right_x + 0.5f), (int)(corners.bottom_right_y + 0.5f)),
        cv::Point((int)(corners.bottom_left_x + 0.5f), (int)(corners.bottom_left_y + 0.5f))
    };
    for(int i = 0; i < 4; ++i)
    {
        cv::line(image, points[i], points[(i + 1) % 4], color, 1, cv::LINE_AA);
    }
}

int main(int argc, char** argv)
{
    assert(argc == 3 || argc == 6);
    cv::Mat full = cv::imread(argv[1], cv::IMREAD_COLOR);
    assert(!full.empty());

    cv::Mat small;
    cv::resize(full, small, cv::Size(160, 120), 0, 0, cv::INTER_AREA);
    const int red_r_min = argc == 6 ? std::atoi(argv[3]) : 120;
    const int red_g_max = argc == 6 ? std::atoi(argv[4]) : 70;
    const int red_b_max = argc == 6 ? std::atoi(argv[5]) : 70;
    const RedBoundaryScanConfig scan = {50, 110, 90, 0, red_r_min, red_g_max, red_b_max, 512, 18};
    RedBoundaryContour contour = {};
    assert(find_first_red_component_boundary_bgr(small, scan, &contour));

    int upper_by_x[160] = {0};
    int lower_by_x[160] = {0};
    uint8_t seen[160] = {0};
    for(int x = 0; x < 160; ++x)
    {
        upper_by_x[x] = small.rows - 1;
    }
    for(int i = 0; i < contour.point_count; ++i)
    {
        const int x = contour.x[i];
        const int y = contour.y[i];
        if(x < 0 || x >= small.cols || y < 0 || y >= small.rows)
        {
            continue;
        }
        seen[x] = 1;
        if(y < upper_by_x[x]) upper_by_x[x] = y;
        if(y > lower_by_x[x]) lower_by_x[x] = y;
    }

    int column_x[160] = {0};
    int column_upper_y[160] = {0};
    int column_lower_y[160] = {0};
    int total_columns = 0;
    for(int x = 0; x < small.cols; ++x)
    {
        if(!seen[x]) continue;
        column_x[total_columns] = x;
        column_upper_y[total_columns] = upper_by_x[x];
        column_lower_y[total_columns] = lower_by_x[x];
        ++total_columns;
    }

    const RedColumnEnvelopeRun run = select_red_upper_envelope_run(column_x,
                                                                      column_upper_y,
                                                                      total_columns,
                                                                      5,
                                                                      4);
    if(!run.valid)
    {
        for(int i = 0; i < contour.point_count; ++i)
        {
            cv::circle(full,
                       cv::Point(contour.x[i] * 2, contour.y[i] * 2),
                       1,
                       cv::Scalar(0, 255, 0),
                       cv::FILLED,
                       cv::LINE_AA);
        }
        std::printf("contour-only points=%d bounds=(%d,%d)-(%d,%d) columns=%d\n",
                    contour.point_count,
                    contour.min_x * 2,
                    contour.min_y * 2,
                    contour.max_x * 2,
                    contour.max_y * 2,
                    contour.column_count);
        assert(cv::imwrite(argv[2], full));
        return 2;
    }
    const RedEdgeLineFit upper = fit_red_edge_line_from_points(column_x,
                                                                 column_upper_y,
                                                                 run.start_idx,
                                                                 run.end_idx,
                                                                 5,
                                                                 small.rows);
    assert(upper.valid);

    int lower_max_y = 0;
    for(int i = run.start_idx; i <= run.end_idx; ++i)
    {
        if(column_lower_y[i] > lower_max_y) lower_max_y = column_lower_y[i];
    }
    const RedTriggerComponent component = {
        true,
        upper.first_x,
        upper.min_y,
        upper.last_x,
        lower_max_y,
        upper.first_y,
        upper.last_y,
        column_lower_y[run.start_idx],
        column_lower_y[run.end_idx],
        upper.point_count,
        upper.center_x,
        upper.center_y
    };
    const RedTriggerComponent component320 = scale_red_trigger_component_2x(component);
    const RedRoiCorners current = make_red_roi_corners_scaled_angle(component320, 50, 36, 0, 1.5f, 10.0f);
    const RedRoiCorners unscaled = make_red_roi_corners_scaled_angle(component320, 50, 36, 0, 1.0f, 10.0f);
    assert(current.valid && unscaled.valid);

    for(int i = 0; i < contour.point_count; ++i)
    {
        const cv::Point point(contour.x[i] * 2, contour.y[i] * 2);
        cv::circle(full, point, 1, cv::Scalar(0, 255, 0), cv::FILLED, cv::LINE_AA);
    }
    cv::line(full,
             cv::Point(component320.minx, component320.first_y),
             cv::Point(component320.maxx, component320.last_y),
             cv::Scalar(255, 0, 0), 1, cv::LINE_AA);
    cv::line(full,
             cv::Point(component320.minx, component320.lower_first_y),
             cv::Point(component320.maxx, component320.lower_last_y),
             cv::Scalar(255, 255, 0), 1, cv::LINE_AA);
    draw_corners(full, current, cv::Scalar(0, 0, 255));
    draw_corners(full, unscaled, cv::Scalar(0, 255, 255));

    const float edge_angle_deg = std::atan2((float)(component.last_y - component.first_y),
                                             (float)(component.maxx - component.minx)) * 57.2957795f;
    std::printf("contour=%d cols=%d upper=(%d,%d)-(%d,%d) lower=(%d,%d)-(%d,%d) angle=%.2f\n",
                contour.point_count,
                component.area,
                component320.minx,
                component320.first_y,
                component320.maxx,
                component320.last_y,
                component320.minx,
                component320.lower_first_y,
                component320.maxx,
                component320.lower_last_y,
                edge_angle_deg);
    std::printf("current-red TL=(%.1f,%.1f) TR=(%.1f,%.1f) BR=(%.1f,%.1f) BL=(%.1f,%.1f)\n",
                current.top_left_x, current.top_left_y, current.top_right_x, current.top_right_y,
                current.bottom_right_x, current.bottom_right_y, current.bottom_left_x, current.bottom_left_y);
    std::printf("unscaled-yellow TL=(%.1f,%.1f) TR=(%.1f,%.1f) BR=(%.1f,%.1f) BL=(%.1f,%.1f)\n",
                unscaled.top_left_x, unscaled.top_left_y, unscaled.top_right_x, unscaled.top_right_y,
                unscaled.bottom_right_x, unscaled.bottom_right_y, unscaled.bottom_left_x, unscaled.bottom_left_y);
    assert(cv::imwrite(argv[2], full));
    return 0;
}
