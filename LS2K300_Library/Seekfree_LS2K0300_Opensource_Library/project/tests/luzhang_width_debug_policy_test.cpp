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

    const LuzhangWidthDebugSample point_20_unavailable = make_luzhang_width_debug_sample(
        20, 21, 48, 79);
    assert(!point_20_unavailable.valid);

    const LuzhangWidthDebugSample invalid_left = make_luzhang_width_debug_sample(
        20, 21, 48, 79);
    assert(!invalid_left.valid);

    const LuzhangWidthDebugSample invalid_right = make_luzhang_width_debug_sample(
        21, 20, 48, 79);
    assert(!invalid_right.valid);

    return 0;
}
