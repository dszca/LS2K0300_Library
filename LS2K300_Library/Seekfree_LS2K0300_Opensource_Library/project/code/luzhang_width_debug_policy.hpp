#pragma once

struct LuzhangWidthDebugSample
{
    bool valid;
    long long width;
};

static constexpr int kLuzhangWidthSampleIndex = 15;

static inline LuzhangWidthDebugSample make_luzhang_width_debug_sample(int left_edge_count,
                                                                        int right_edge_count,
                                                                        int left_preview_x,
                                                                        int right_preview_x)
{
    if(left_edge_count <= kLuzhangWidthSampleIndex ||
       right_edge_count <= kLuzhangWidthSampleIndex)
    {
        return {false, 0};
    }

    const long long delta = static_cast<long long>(left_preview_x) -
                            static_cast<long long>(right_preview_x);
    return {true, (delta >= 0) ? delta : -delta};
}
