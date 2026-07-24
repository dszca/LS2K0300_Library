#include <cassert>
#include <limits>

#include "luzhang_trigger.hpp"

int main()
{
    assert(kLuzhangRecognitionCooldownDistance == 5000);
    assert(is_luzhang_detection_blocked_after_recognition(true, 0));
    assert(is_luzhang_detection_blocked_after_recognition(true, 4999));
    assert(!is_luzhang_detection_blocked_after_recognition(true, 5000));
    assert(!is_luzhang_detection_blocked_after_recognition(false, 0));

    const LuzhangTriggerDecision right_side_obstacle = evaluate_luzhang_trigger(
        true, true, true, false, false, 80, 50, 1, 0);
    assert(right_side_obstacle.trigger);
    assert(right_side_obstacle.direction == -1);

    const LuzhangTriggerDecision left_side_obstacle = evaluate_luzhang_trigger(
        true, true, true, false, false, 50, 80, 0, 1);
    assert(left_side_obstacle.trigger);
    assert(left_side_obstacle.direction == 1);

    const LuzhangTriggerDecision width_30_allowed = evaluate_luzhang_trigger(
        true, true, true, false, false, 80, 50, 1, 0);
    assert(width_30_allowed.trigger);

    const LuzhangTriggerDecision width_31_allowed = evaluate_luzhang_trigger(
        true, true, true, false, false, 81, 50, 1, 0);
    assert(width_31_allowed.trigger);

    const LuzhangTriggerDecision width_34_allowed = evaluate_luzhang_trigger(
        true, true, true, false, false, 84, 50, 1, 0);
    assert(width_34_allowed.trigger);

    const LuzhangTriggerDecision width_35_rejected = evaluate_luzhang_trigger(
        true, true, true, false, false, 85, 50, 1, 0);
    assert(!width_35_rejected.trigger);

    const LuzhangTriggerDecision red_slowdown_component_missing = evaluate_luzhang_trigger(
        true, true, false, false, false, 80, 50, 1, 0);
    assert(!red_slowdown_component_missing.trigger);

    const LuzhangTriggerDecision extreme_width_rejected = evaluate_luzhang_trigger(
        true, true, true, false, false, std::numeric_limits<int>::min(), 0, 1, 0);
    assert(!extreme_width_rejected.trigger);
    assert(extreme_width_rejected.direction == 0);

    const LuzhangTriggerDecision left_edge_missing = evaluate_luzhang_trigger(
        false, true, true, false, false, 80, 50, 1, 0);
    assert(!left_edge_missing.trigger);

    const LuzhangTriggerDecision right_edge_missing = evaluate_luzhang_trigger(
        true, false, true, false, false, 80, 50, 1, 0);
    assert(!right_edge_missing.trigger);

    const LuzhangTriggerDecision class_prepare_active = evaluate_luzhang_trigger(
        true, true, true, true, false, 80, 50, 1, 0);
    assert(!class_prepare_active.trigger);

    const LuzhangTriggerDecision class_task_active = evaluate_luzhang_trigger(
        true, true, true, false, true, 80, 50, 0, 1);
    assert(!class_task_active.trigger);

    const LuzhangTriggerDecision same_ifzhi_one = evaluate_luzhang_trigger(
        true, true, true, false, false, 80, 50, 1, 1);
    assert(!same_ifzhi_one.trigger);

    const LuzhangTriggerDecision same_ifzhi_zero = evaluate_luzhang_trigger(
        true, true, true, false, false, 80, 50, 0, 0);
    assert(!same_ifzhi_zero.trigger);

    assert(!is_red_task_blocked_by_luzhang(0));
    assert(is_red_task_blocked_by_luzhang(1));
    assert(is_red_task_blocked_by_luzhang(-1));

    assert(is_luzhang_detection_allowed_for_roundabout(0));
    assert(!is_luzhang_detection_allowed_for_roundabout(1));
    assert(!is_luzhang_detection_allowed_for_roundabout(2));
    assert(!is_luzhang_detection_allowed_for_roundabout(3));

    assert(apply_luzhang_initial_error_offset(1, 0, -1, 3.0f) == -12.0f);
    assert(apply_luzhang_initial_error_offset(1, 3999, 1, -3.0f) == 12.0f);
    assert(apply_luzhang_initial_error_offset(1, 4000, -1, 3.0f) == 3.0f);
    assert(apply_luzhang_initial_error_offset(0, 0, -1, 3.0f) == 3.0f);
    assert(apply_luzhang_initial_error_offset(1, 0, 0, 3.0f) == 3.0f);

    return 0;
}
