#include <cassert>

#include "red_trigger_component.hpp"

int main()
{
    const RedTriggerComponent comp = {true, 12, 18, 48, 60, 20, 58, 9, 30, 44};

    const RedTriggerComponent mapped = scale_red_trigger_component_2x(comp);

    assert(mapped.valid);
    assert(mapped.minx == 24);
    assert(mapped.miny == 36);
    assert(mapped.maxx == 96);
    assert(mapped.maxy == 120);
    assert(mapped.first_y == 40);
    assert(mapped.last_y == 116);
    assert(mapped.area == 9);
    assert(mapped.center_x == 60);
    assert(mapped.center_y == 88);

    const RedTriggerComponent horizontal_edge = {true, 40, 100, 80, 100, 100, 100, 20, 60, 110};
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

    return 0;
}
