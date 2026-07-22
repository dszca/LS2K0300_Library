#include <cassert>

#include "zebra_raoxing_stop_policy.hpp"

int main()
{
    ZebraRaoxingStopState state = {false, 0, 0, false};

    update_zebra_raoxing_stop_state(state, 1, 1, 1);
    assert(!state.armed);
    assert(state.count == 0);
    assert(!state.stop);

    update_zebra_raoxing_stop_state(state, 2, 1, 1);
    assert(state.armed);
    assert(state.count == 0); // 达到两条斑马线时已经存在的绕行不算新置位

    update_zebra_raoxing_stop_state(state, 2, 0, 1);
    update_zebra_raoxing_stop_state(state, 2, 2, 1);
    assert(state.count == 1);
    assert(state.stop);

    update_zebra_raoxing_stop_state(state, 2, 2, 1);
    assert(state.count == 1); // 同一绕行保持期间不重复计数

    const ZebraElementStopConfig disabled = {false, false};
    assert(!should_stop_after_zebra_for_element(2, true, false, disabled));
    assert(!should_stop_after_zebra_for_element(2, false, true, disabled));

    const ZebraElementStopConfig shizi_only = {true, false};
    assert(should_stop_after_zebra_for_element(2, true, false, shizi_only));
    assert(!should_stop_after_zebra_for_element(2, false, true, shizi_only));

    const ZebraElementStopConfig yuanhuan_only = {false, true};
    assert(should_stop_after_zebra_for_element(2, false, true, yuanhuan_only));
    assert(!should_stop_after_zebra_for_element(1, true, true, yuanhuan_only));

    return 0;
}
