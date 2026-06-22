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

    assert(is_red_pixel_dominant_bgr(70, 120, 170, 90, 30, 42));  // 曝光后 G 偏高，但 R 仍明显占优
    assert(!is_red_pixel_dominant_bgr(25, 145, 170, 90, 30, 42)); // 偏黄橙，R 对 G 优势不足
    assert(!is_red_pixel_dominant_bgr(130, 130, 150, 90, 30, 42)); // 亮灰/偏白，R 优势不足
    assert(!is_red_pixel_dominant_bgr(20, 25, 80, 90, 30, 42));   // 太暗，即使比例像红也不触发
    assert(!is_red_pixel_dominant_bgr(120, 40, 150, 90, 25, 25)); // 蓝紫色：B 太接近 R，不能只因 R 略高就当红
    assert(!is_red_pixel_candidate_bgr(120, 40, 150, 90, 25, 25, 150, 90, 8)); // 蓝紫色同样不能走综合红色候选
    assert(is_red_pixel_candidate_bgr(150, 155, 170, 90, 30, 42, 150, 90, 8)); // 红块上沿反光发白，R 仍略占优
    assert(!is_red_pixel_candidate_bgr(160, 160, 165, 90, 30, 42, 150, 90, 8)); // 纯白高光，R 优势不足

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

    return 0;
}
