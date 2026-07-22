#include <cassert>

#include "zebra_red_stop_policy.hpp"

int main()
{
    assert(classification_detour_mode(false, 0) == 0);
    assert(classification_detour_mode(false, 1) == 0);
    assert(classification_detour_mode(true, 0) == 1);
    assert(classification_detour_mode(true, 1) == 2);
    assert(classification_detour_mode(true, 2) == 0);

    assert(!is_red_slowdown_enabled_for_zebra(false, 2));
    assert(is_red_slowdown_enabled_for_zebra(false, 3));
    assert(is_red_slowdown_enabled_for_zebra(true, 0));

    assert(!should_latch_zebra_first_recognition_stop(2, false, true));
    assert(should_latch_zebra_first_recognition_stop(3, false, true));
    assert(!should_latch_zebra_first_recognition_stop(3, true, true));
    assert(!should_latch_zebra_first_recognition_stop(3, false, false));
    return 0;
}
