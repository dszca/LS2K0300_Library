#include <cassert>

#include "round_state2_exit_seed_policy.hpp"

int main()
{
    assert(should_exit_round_state2_on_straight(2, 3001, true, false));
    assert(should_exit_round_state2_on_straight(2, 3001, false, true));
    assert(!should_exit_round_state2_on_straight(2, 3000, true, true));
    assert(!should_exit_round_state2_on_straight(1, 4000, true, true));
    assert(!should_exit_round_state2_on_straight(2, 4000, false, false));

    assert(should_rescan_seed_pair(80.0f, 60.0f, 35.0f));
    assert(should_rescan_seed_pair(60.0f, 80.0f, 34.0f));
    assert(should_rescan_seed_pair(60.0f, 80.0f, 35.0f));
    assert(!should_rescan_seed_pair(60.0f, 80.0f, 20.0f));
    return 0;
}
