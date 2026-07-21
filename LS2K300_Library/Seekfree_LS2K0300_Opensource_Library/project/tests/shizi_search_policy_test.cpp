#include <cassert>

#include "shizi_search_policy.hpp"

static void test_candidate_requires_consecutive_confirmation()
{
    ShiziSearchWindow window = {false, 0, 0};

    update_shizi_search_window(window, true, 0, 3, 3000);
    assert(!window.active);
    assert(window.confirm_count == 1);

    update_shizi_search_window(window, true, 0, 3, 3000);
    assert(!window.active);
    assert(window.confirm_count == 2);

    update_shizi_search_window(window, false, 0, 3, 3000);
    assert(!window.active);
    assert(window.confirm_count == 0);

    update_shizi_search_window(window, true, 0, 3, 3000);
    update_shizi_search_window(window, true, 0, 3, 3000);
    update_shizi_search_window(window, true, 0, 3, 3000);
    assert(window.active);
    assert(window.distance == 0);
    assert(window.confirm_count == 0);
}

static void test_active_window_ignores_candidates_and_negative_encoder_distance()
{
    ShiziSearchWindow window = {true, 50, 7};

    update_shizi_search_window(window, true, 25, 3, 3000);
    assert(window.active);
    assert(window.distance == 75);
    assert(window.confirm_count == 0);

    update_shizi_search_window(window, false, -20, 3, 3000);
    assert(window.active);
    assert(window.distance == 75);
    assert(window.confirm_count == 0);
}

static void test_window_closes_at_3000_and_restarts_confirmation_on_same_frame()
{
    ShiziSearchWindow window = {true, 2999, 0};

    update_shizi_search_window(window, false, 0, 3, 3000);
    assert(window.active);
    assert(window.distance == 2999);
    assert(window.confirm_count == 0);

    update_shizi_search_window(window, true, 1, 3, 3000);
    assert(!window.active);
    assert(window.distance == 0);
    assert(window.confirm_count == 1);
}

static void test_search_start_row_depends_on_window_state()
{
    assert(select_shizi_search_start_row(false, 30, 8) == 30);
    assert(select_shizi_search_start_row(true, 30, 8) == 8);
}

int main()
{
    test_candidate_requires_consecutive_confirmation();
    test_active_window_ignores_candidates_and_negative_encoder_distance();
    test_window_closes_at_3000_and_restarts_confirmation_on_same_frame();
    test_search_start_row_depends_on_window_state();
}
