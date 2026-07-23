#include <cassert>

#include "podao_priority_policy.hpp"

int main()
{
    assert(is_podao_entry_allowed_at_highest_priority(true, true));
    assert(!is_podao_entry_allowed_at_highest_priority(false, true));
    assert(!is_podao_entry_allowed_at_highest_priority(true, false));

    assert(should_clear_non_podao_states_on_entry(0, 1));
    assert(!should_clear_non_podao_states_on_entry(0, 0));
    assert(!should_clear_non_podao_states_on_entry(1, 2));
    return 0;
}
