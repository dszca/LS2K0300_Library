#include <cassert>

#include "red_edge_luzhang_policy.hpp"

int main()
{
    assert(should_enter_luzhang_for_red_edge_connection(true, false, false, false));
    assert(!should_enter_luzhang_for_red_edge_connection(false, false, false, false));
    assert(!should_enter_luzhang_for_red_edge_connection(true, true, false, false));
    assert(!should_enter_luzhang_for_red_edge_connection(true, false, true, false));
    assert(!should_enter_luzhang_for_red_edge_connection(true, false, false, true));
    return 0;
}
