#pragma once

struct ShortMidlinePreviewError
{
    bool extrapolated;
    float lateral_error_px;
};

static inline ShortMidlinePreviewError estimate_short_midline_preview_error(const float mid[][2],
                                                                             int point_count,
                                                                             int preview_index,
                                                                             float center_x,
                                                                             int slope_sample_offset,
                                                                             float slope_gain)
{
    if(mid == nullptr || point_count <= 1)
    {
        return {false, 0.0f};
    }

    const int last_index = point_count - 1;
    if(preview_index <= last_index)
    {
        return {false, 0.0f};
    }

    const int safe_offset = (slope_sample_offset > 0) ? slope_sample_offset : 1;
    int slope_start_index = last_index - safe_offset;
    if(slope_start_index < 0)
    {
        slope_start_index = 0;
    }
    if(slope_start_index >= last_index)
    {
        return {false, 0.0f};
    }

    const float slope_per_point =
        (mid[last_index][0] - mid[slope_start_index][0]) /
        (float)(last_index - slope_start_index);
    const float base_error_px = mid[last_index][0] - center_x;
    const float missing_preview_points = (float)(preview_index - last_index);
    return {true, base_error_px + slope_per_point * missing_preview_points * slope_gain};
}
