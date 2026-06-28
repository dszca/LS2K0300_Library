#include <cassert>
#include <cstdint>

#include "curve_pid_hysteresis.hpp"

int main()
{
    const float on_score = 18.0f;
    const float hysteresis = 3.0f;

    assert(curve_pid_next_diff_active(17.9f, on_score, hysteresis, 0) == 0);
    assert(curve_pid_next_diff_active(18.0f, on_score, hysteresis, 0) == 1);
    assert(curve_pid_next_diff_active(17.0f, on_score, hysteresis, 1) == 1);
    assert(curve_pid_next_diff_active(15.1f, on_score, hysteresis, 1) == 1);
    assert(curve_pid_next_diff_active(15.0f, on_score, hysteresis, 1) == 0);
    assert(curve_pid_next_diff_active(14.9f, on_score, hysteresis, 1) == 0);

    assert(curve_pid_next_diff_active(17.9f, on_score, -1.0f, 1) == 0);
    assert(curve_pid_next_diff_active(-1.0f, on_score, hysteresis, 1) == 0);

    assert(curve_pid_select_base_speed(100.0f, 82.0f, 0) == 100.0f);
    assert(curve_pid_select_base_speed(100.0f, 82.0f, 1) == 82.0f);
    assert(curve_pid_select_preview_index(33, 24, 0) == 33);
    assert(curve_pid_select_preview_index(33, 24, 1) == 24);

    return 0;
}
