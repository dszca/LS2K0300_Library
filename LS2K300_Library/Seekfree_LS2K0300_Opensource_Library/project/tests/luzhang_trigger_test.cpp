#include <cassert>
#include <limits>

#include "luzhang_trigger.hpp"

int main()
{
    const LuzhangTriggerDecision right_side_obstacle = evaluate_luzhang_trigger(
        true, true, false, false, 80, 50, 1, 0);
    assert(right_side_obstacle.trigger);
    assert(right_side_obstacle.direction == -1);

    const LuzhangTriggerDecision left_side_obstacle = evaluate_luzhang_trigger(
        true, true, false, false, 50, 80, 0, 1);
    assert(left_side_obstacle.trigger);
    assert(left_side_obstacle.direction == 1);

    const LuzhangTriggerDecision width_30_allowed = evaluate_luzhang_trigger(
        true, true, false, false, 80, 50, 1, 0);
    assert(width_30_allowed.trigger);

    const LuzhangTriggerDecision width_31_rejected = evaluate_luzhang_trigger(
        true, true, false, false, 81, 50, 1, 0);
    assert(!width_31_rejected.trigger);
    assert(width_31_rejected.direction == 0);

    const LuzhangTriggerDecision extreme_width_rejected = evaluate_luzhang_trigger(
        true, true, false, false, std::numeric_limits<int>::min(), 0, 1, 0);
    assert(!extreme_width_rejected.trigger);
    assert(extreme_width_rejected.direction == 0);

    const LuzhangTriggerDecision left_edge_missing = evaluate_luzhang_trigger(
        false, true, false, false, 80, 50, 1, 0);
    assert(!left_edge_missing.trigger);

    const LuzhangTriggerDecision right_edge_missing = evaluate_luzhang_trigger(
        true, false, false, false, 80, 50, 1, 0);
    assert(!right_edge_missing.trigger);

    const LuzhangTriggerDecision class_prepare_active = evaluate_luzhang_trigger(
        true, true, true, false, 80, 50, 1, 0);
    assert(!class_prepare_active.trigger);

    const LuzhangTriggerDecision class_task_active = evaluate_luzhang_trigger(
        true, true, false, true, 80, 50, 0, 1);
    assert(!class_task_active.trigger);

    const LuzhangTriggerDecision same_ifzhi_one = evaluate_luzhang_trigger(
        true, true, false, false, 80, 50, 1, 1);
    assert(!same_ifzhi_one.trigger);

    const LuzhangTriggerDecision same_ifzhi_zero = evaluate_luzhang_trigger(
        true, true, false, false, 80, 50, 0, 0);
    assert(!same_ifzhi_zero.trigger);

    assert(!is_red_task_blocked_by_luzhang(0));
    assert(is_red_task_blocked_by_luzhang(1));
    assert(is_red_task_blocked_by_luzhang(-1));

    return 0;
}
