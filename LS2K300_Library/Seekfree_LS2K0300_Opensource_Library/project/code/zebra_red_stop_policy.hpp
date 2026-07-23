#pragma once

static constexpr int kClassDetourErrorDistance = 3000;
static constexpr float kClassDetourErrorOffsetPx = 25.0f;

inline int classification_detour_mode(bool detour_enabled, int big_class)
{
    if(!detour_enabled)
    {
        return 0;
    }
    if(big_class == 0)
    {
        return 1;
    }
    if(big_class == 1)
    {
        return 2;
    }
    return 0;
}

inline float apply_class_detour_error_offset(int task_mode,
                                             int task_progress,
                                             float base_error_px)
{
    if(task_progress >= kClassDetourErrorDistance)
    {
        return base_error_px;
    }
    if(task_mode == 1)
    {
        return base_error_px - kClassDetourErrorOffsetPx; // 左绕：负误差使车辆向左转
    }
    if(task_mode == 2)
    {
        return base_error_px + kClassDetourErrorOffsetPx; // 右绕：正误差使车辆向右转
    }
    return base_error_px;
}

inline bool is_red_slowdown_enabled_for_zebra(bool manual_enable, int zebra_count)
{
    return manual_enable || zebra_count >= 2;
}

inline bool should_latch_zebra_first_recognition_stop(int zebra_count,
                                                       bool already_stopped,
                                                       bool recognition_threshold_reached)
{
    return zebra_count >= 2 &&
           !already_stopped &&
           recognition_threshold_reached;
}
