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

    return 0;
}
