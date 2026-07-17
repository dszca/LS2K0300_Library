#include <cassert>

#include "red_trigger_component.hpp"

int main()
{
    const RedTriggerComponent comp = {true, 12, 18, 48, 60, 20, 58, 50, 62, 9, 30, 44};

    const RedTriggerComponent mapped = scale_red_trigger_component_2x(comp);

    assert(mapped.valid);
    assert(mapped.minx == 24);
    assert(mapped.miny == 36);
    assert(mapped.maxx == 96);
    assert(mapped.maxy == 120);
    assert(mapped.first_y == 40);
    assert(mapped.last_y == 116);
    assert(mapped.lower_first_y == 100);
    assert(mapped.lower_last_y == 124);
    assert(mapped.area == 9);
    assert(mapped.center_x == 60);
    assert(mapped.center_y == 88);

    const RedTriggerComponent horizontal_edge = {true, 40, 100, 80, 100, 100, 100, 108, 112, 20, 60, 110};
    const RedRoiCorners corners = make_red_roi_corners(horizontal_edge, 70, 50, 10);

    assert(corners.valid);
    assert((int)(corners.bottom_left_y + 0.5f) == 90);
    assert((int)(corners.bottom_right_y + 0.5f) == 90);
    assert((int)(corners.top_left_y + 0.5f) == 41);
    assert((int)(corners.top_right_y + 0.5f) == 41);

    const RedRoiCorners shifted_corners = make_red_roi_corners(horizontal_edge, 70, 50, 10, 6.0f);

    assert(shifted_corners.valid);
    assert((int)(shifted_corners.bottom_left_x + 0.5f) == 32);
    assert((int)(shifted_corners.bottom_right_x + 0.5f) == 101);
    assert((int)(shifted_corners.bottom_left_y + 0.5f) == 90);
    assert((int)(shifted_corners.bottom_right_y + 0.5f) == 90);

    const RedTriggerComponent shallow_edge = {true, 40, 98, 80, 104, 100, 106, 108, 112, 20, 60, 110};
    const RedRoiCorners shallow_scaled = make_red_roi_corners_scaled_angle(shallow_edge, 70, 50, 10, 1.5f, 10.0f);
    const RedRoiCorners shallow_plain = make_red_roi_corners(shallow_edge, 70, 50, 10);
    assert(shallow_scaled.valid);
    assert((int)(shallow_scaled.bottom_left_y + 0.5f) == (int)(shallow_plain.bottom_left_y + 0.5f));
    assert((int)(shallow_scaled.bottom_right_y + 0.5f) == (int)(shallow_plain.bottom_right_y + 0.5f));

    const RedTriggerComponent steep_edge = {true, 40, 86, 80, 114, 86, 114, 108, 112, 20, 60, 110};
    const RedRoiCorners steep_scaled = make_red_roi_corners_scaled_angle(steep_edge, 70, 50, 10, 1.5f, 10.0f);
    const RedRoiCorners steep_plain = make_red_roi_corners(steep_edge, 70, 50, 10);
    assert(steep_scaled.valid);
    assert(steep_plain.valid);
    assert((steep_scaled.bottom_right_y - steep_scaled.bottom_left_y) >
           (steep_plain.bottom_right_y - steep_plain.bottom_left_y));

    const RedUpperEdgeLine upper_line = make_red_upper_edge_line(horizontal_edge);
    assert(upper_line.valid);
    assert((int)(upper_line.left_x + 0.5f) == 40);
    assert((int)(upper_line.left_y + 0.5f) == 100);
    assert((int)(upper_line.right_x + 0.5f) == 80);
    assert((int)(upper_line.right_y + 0.5f) == 100);

    const RedLowerEdgeLine lower_line = make_red_lower_edge_line(horizontal_edge);
    assert(lower_line.valid);
    assert((int)(lower_line.left_x + 0.5f) == 40);
    assert((int)(lower_line.left_y + 0.5f) == 108);
    assert((int)(lower_line.right_x + 0.5f) == 80);
    assert((int)(lower_line.right_y + 0.5f) == 112);

    assert(is_red_pixel_basic_bgr(20, 25, 170, 120, 50, 50));       // 基础 RGB 三通道：R 高，G/B 分别低
    assert(!is_red_pixel_basic_bgr(20, 55, 170, 120, 50, 50));      // G 单独超上限，不算红
    assert(!is_red_pixel_basic_bgr(55, 25, 170, 120, 50, 50));      // B 单独超上限，不算红
    assert(!is_red_pixel_basic_bgr(20, 25, 110, 120, 50, 50));      // R 单独低于下限，不算红
    assert(!is_red_pixel_candidate_bgr(150, 155, 170, 120, 50, 50)); // 高光/偏白不再走综合候选
    assert(is_red_pixel_hsv_bgr(90, 100, 180, 12, 170, 70, 50));    // 反光红：G/B 偏高导致 RGB 易漏，但 HSV 仍应判红
    assert(!is_red_pixel_hsv_bgr(170, 170, 180, 12, 170, 70, 50));  // 偏白/低饱和反光不算红
    assert(!is_red_pixel_hsv_bgr(180, 40, 40, 12, 170, 70, 50));    // 蓝色高饱和但 hue 不在红区
    assert(!is_red_pixel_hsv_bgr(10, 10, 45, 12, 170, 70, 50));     // 过暗红色不算有效定位红
    const RedBottomEdgePoint red_bottom_points[] = {
        {10, 54},
        {11, 55},
        {13, 57},
        {14, 58},
        {15, 59}
    };
    const RedBottomEdgeGroup red_bottom_group = select_red_bottom_edge_group(red_bottom_points, 5, 1);
    assert(red_bottom_group.valid);
    assert(red_bottom_group.start_idx == 0);
    assert(red_bottom_group.end_idx == 4);
    assert(red_bottom_group.point_count == 5);

    const RedBottomEdgePoint split_red_points[] = {
        {20, 60},
        {22, 61}
    };
    const RedBottomEdgeGroup split_red_group = select_red_bottom_edge_group(split_red_points, 2, 1);
    assert(split_red_group.valid);
    assert(split_red_group.start_idx == 0);
    assert(split_red_group.end_idx == 1);
    assert(split_red_group.point_count == 2);

    const RedBottomEdgeGroup two_step_red_group = select_red_bottom_edge_group(split_red_points, 2, 2);
    assert(two_step_red_group.valid);
    assert(two_step_red_group.start_idx == 0);
    assert(two_step_red_group.end_idx == 1);
    assert(two_step_red_group.point_count == 2);

    const int envelope_x[] = {40, 41, 42, 43, 44, 45, 46, 47, 48, 49, 50, 51};
    const int envelope_y[] = {42, 42, 43, 43, 44, 44, 66, 66, 65, 65, 64, 64};
    const RedColumnEnvelopeRun bottom_envelope =
        select_red_lower_envelope_run(envelope_x, envelope_y, 12, 5, 3);
    assert(bottom_envelope.valid);
    assert(bottom_envelope.start_idx == 6);
    assert(bottom_envelope.end_idx == 11);
    assert(bottom_envelope.point_count == 6);

    const int upper_envelope_x[] = {20, 21, 22, 23, 24, 25, 26, 27};
    const int upper_envelope_y[] = {64, 63, 62, 12, 13, 14, 15, 16};
    const RedColumnEnvelopeRun upper_envelope =
        select_red_upper_envelope_run(upper_envelope_x, upper_envelope_y, 8, 5, 3);
    assert(upper_envelope.valid);
    assert(upper_envelope.start_idx == 3);
    assert(upper_envelope.end_idx == 7);
    assert(upper_envelope.point_count == 5);

    const int seeded_top_x[] = {30, 31, 32, 33, 34, 35, 36, 37, 38, 39, 40, 41};
    const int seeded_top_y[] = {48, 48, 49, 49, 50, 50, 18, 18, 19, 19, 20, 20};
    const int seeded_lower_y[] = {56, 56, 56, 56, 56, 56, 40, 40, 40, 40, 40, 40};
    const RedColumnEnvelopeRun seeded_top_envelope =
        select_red_seeded_top_envelope_run(seeded_top_x, seeded_top_y, seeded_lower_y, 12, 5, 3);
    assert(seeded_top_envelope.valid);
    assert(seeded_top_envelope.start_idx == 0);
    assert(seeded_top_envelope.end_idx == 5);
    assert(seeded_top_envelope.point_count == 6);

    const int edge_fit_x[] = {30, 31, 32, 33, 34};
    const int edge_fit_y[] = {42, 44, 46, 48, 50};
    const RedEdgeLineFit edge_fit = fit_red_edge_line_from_points(edge_fit_x, edge_fit_y, 0, 4, 5, 120);
    assert(edge_fit.valid);
    assert(edge_fit.first_x == 30);
    assert(edge_fit.last_x == 34);
    assert(edge_fit.first_y == 42);
    assert(edge_fit.last_y == 50);
    assert(edge_fit.min_y == 42);
    assert(edge_fit.max_y == 50);
    assert(edge_fit.point_count == 5);

    const RedEdgeLineFit too_short_fit = fit_red_edge_line_from_points(edge_fit_x, edge_fit_y, 0, 3, 5, 120);
    assert(!too_short_fit.valid);

    return 0;
}
