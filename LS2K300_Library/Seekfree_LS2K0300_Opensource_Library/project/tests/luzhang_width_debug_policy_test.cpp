#include <cassert>

#include "luzhang_width_debug_policy.hpp"

int main()
{
    const LuzhangWidthDebugSample valid = make_luzhang_width_debug_sample(
        32, 32, 48, 79);
    assert(valid.valid);
    assert(valid.width == 31);

    const LuzhangWidthDebugSample fixed_point_available = make_luzhang_width_debug_sample(
        24, 24, 48, 79);
    assert(fixed_point_available.valid);
    assert(fixed_point_available.width == 31);

    const LuzhangWidthDebugSample point_15_available = make_luzhang_width_debug_sample(
        16, 16, 48, 79);
    assert(point_15_available.valid);

    const LuzhangWidthDebugSample invalid_left = make_luzhang_width_debug_sample(
        15, 16, 48, 79);
    assert(!invalid_left.valid);

    const LuzhangWidthDebugSample invalid_right = make_luzhang_width_debug_sample(
        16, 15, 48, 79);
    assert(!invalid_right.valid);

    return 0;
}
