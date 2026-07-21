#include <cassert>

#include "track_error_limit.hpp"

int main()
{
    assert(apply_shizi_initial_error_limit(1, 2999, true, 12.0f, 5.0f) == 5.0f);
    assert(apply_shizi_initial_error_limit(1, 2999, true, -12.0f, 5.0f) == -5.0f);
    assert(apply_shizi_initial_error_limit(1, 2999, true, 4.0f, 5.0f) == 4.0f);
    assert(apply_shizi_initial_error_limit(1, 2999, false, 12.0f, 5.0f) == 12.0f);
    assert(apply_shizi_initial_error_limit(1, 3000, true, 12.0f, 5.0f) == 12.0f);
    assert(apply_shizi_initial_error_limit(0, 100, true, -12.0f, 5.0f) == -12.0f);
    assert(apply_shizi_initial_error_limit(1, 100, true, 12.0f, 0.0f) == 12.0f);
}
