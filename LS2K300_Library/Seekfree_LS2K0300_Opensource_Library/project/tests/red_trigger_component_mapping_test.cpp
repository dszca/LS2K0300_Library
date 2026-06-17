#include <cassert>

#include "red_trigger_component.hpp"

int main()
{
    RedTriggerComponent comp = {true, 12, 18, 48, 60, 20, 58, 9, 30, 44};

    RedTriggerComponent mapped = scale_red_trigger_component_2x(comp);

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

    return 0;
}
