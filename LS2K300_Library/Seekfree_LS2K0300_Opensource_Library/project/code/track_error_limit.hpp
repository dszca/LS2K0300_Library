#pragma once

inline float clamp_tracking_error_abs(float error_px, float max_abs_error_px)
{
    if(max_abs_error_px <= 0.0f)
    {
        return error_px;
    }

    if(error_px > max_abs_error_px)
    {
        return max_abs_error_px;
    }
    if(error_px < -max_abs_error_px)
    {
        return -max_abs_error_px;
    }
    return error_px;
}

inline float apply_shizi_initial_error_limit(int shizi_state,
                                              int distance,
                                              bool initial_rescan_active,
                                              float error_px,
                                              float max_abs_error_px)
{
    if(shizi_state != 1 || distance >= 3000 || !initial_rescan_active || max_abs_error_px <= 0.0f)
    {
        return error_px;
    }

    return clamp_tracking_error_abs(error_px, max_abs_error_px);
}
