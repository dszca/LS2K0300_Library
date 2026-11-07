#pragma once

static constexpr int kClassDetourErrorDistance = 3000;
static constexpr int kClassDetourPreviewIndex = 8;
static constexpr float kClassDetourErrorOffsetPx = 10.0f;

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
        return base_error_px - kClassDetourErrorOffsetPx; // 左绕：沿左边线基础上再向左叠加 10 像素误差
    }
    if(task_mode == 2)
    {
        return base_error_px + kClassDetourErrorOffsetPx; // 右绕：沿右边线基础上再向右叠加 10 像素误差
    }
    return base_error_px;
}

inline bool is_red_slowdown_enabled(bool manual_enable)
{
    return manual_enable;
}

inline bool should_stop_immediately_after_zebra(int zebra_count)
{
    return zebra_count >= 2;
}

inline bool should_release_motor_pwm_after_zebra_stop(int zebra_count)
{
    return should_stop_immediately_after_zebra(zebra_count);
}
