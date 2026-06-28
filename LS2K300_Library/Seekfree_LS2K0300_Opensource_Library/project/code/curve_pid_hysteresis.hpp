#ifndef CURVE_PID_HYSTERESIS_HPP
#define CURVE_PID_HYSTERESIS_HPP

#include <cstdint>

static inline uint8_t curve_pid_next_diff_active(float score_px,
                                                 float on_score_px,
                                                 float hysteresis_px,
                                                 uint8_t was_active)
{
    if(on_score_px < 0.0f)
    {
        on_score_px = 0.0f;
    }
    if(hysteresis_px < 0.0f)
    {
        hysteresis_px = 0.0f;
    }

    float off_score_px = on_score_px - hysteresis_px;
    if(off_score_px < 0.0f)
    {
        off_score_px = 0.0f;
    }

    if(was_active)
    {
        return (score_px <= off_score_px) ? 0 : 1;
    }
    return (score_px >= on_score_px) ? 1 : 0;
}

static inline float curve_pid_select_base_speed(float normal_speed,
                                                float curve_speed,
                                                uint8_t curve_active)
{
    return curve_active ? curve_speed : normal_speed;
}

static inline int curve_pid_select_preview_index(int normal_preview_index,
                                                 int curve_preview_index,
                                                 uint8_t curve_active)
{
    return curve_active ? curve_preview_index : normal_preview_index;
}

#endif
