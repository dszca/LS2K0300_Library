#include <cassert>

#include "zebra_red_stop_policy.hpp"

int main()
{
    assert(kClassDetourPreviewIndex == 8);
    assert(classification_detour_mode(false, 0) == 0);
    assert(classification_detour_mode(false, 1) == 0);
    assert(classification_detour_mode(true, 0) == 1);
    assert(classification_detour_mode(true, 1) == 2);
    assert(classification_detour_mode(true, 2) == 0);

    assert(apply_class_detour_error_offset(1, 0, 0.0f) == -10.0f);
    assert(apply_class_detour_error_offset(2, 2999, 0.0f) == 10.0f);
    assert(apply_class_detour_error_offset(1, 3000, 3.0f) == 3.0f);
    assert(apply_class_detour_error_offset(0, 0, 3.0f) == 3.0f);

    assert(!is_red_slowdown_enabled(false));
    assert(is_red_slowdown_enabled(true));

    assert(!should_stop_immediately_after_zebra(1));
    assert(!should_stop_immediately_after_zebra(2));
    assert(should_stop_immediately_after_zebra(3));

    assert(!should_release_motor_pwm_after_zebra_stop(1));
    assert(!should_release_motor_pwm_after_zebra_stop(2));
    assert(should_release_motor_pwm_after_zebra_stop(3));
    return 0;
}
