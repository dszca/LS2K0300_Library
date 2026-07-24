#include <cassert>

#include "red_edge_luzhang_policy.hpp"

int main()
{
    assert(should_enter_luzhang_for_red_edge_connection(true, false, false, false));
    assert(!should_enter_luzhang_for_red_edge_connection(false, false, false, false));
    assert(!should_enter_luzhang_for_red_edge_connection(true, true, false, false));
    assert(!should_enter_luzhang_for_red_edge_connection(true, false, true, false));
    assert(!should_enter_luzhang_for_red_edge_connection(true, false, false, true));

    assert(should_block_red_task_for_red_edge_connection(true));
    assert(!should_block_red_task_for_red_edge_connection(false));
    assert(!is_red_edge_task_block_y_allowed(4));
    assert(is_red_edge_task_block_y_allowed(5));
    assert(is_red_edge_task_block_y_allowed(29));
    assert(is_red_edge_task_block_y_allowed(30));
    assert(!is_luzhang_red_y_allowed(29));
    assert(is_luzhang_red_y_allowed(30));
    return 0;
}
