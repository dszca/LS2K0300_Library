#include <cassert>

#include "short_midline_preview_policy.hpp"

int main()
{
    const float positive_mid[][2] = {{80.0f, 0.0f}, {84.0f, 1.0f}, {88.0f, 2.0f}};
    const ShortMidlinePreviewError positive = estimate_short_midline_preview_error(
        positive_mid, 3, 5, 80.0f, 8, 1.0f);
    assert(positive.extrapolated);
    assert(positive.lateral_error_px == 20.0f);

    const float negative_mid[][2] = {{80.0f, 0.0f}, {76.0f, 1.0f}, {72.0f, 2.0f}};
    const ShortMidlinePreviewError negative = estimate_short_midline_preview_error(
        negative_mid, 3, 5, 80.0f, 8, 1.0f);
    assert(negative.extrapolated);
    assert(negative.lateral_error_px == -20.0f);

    const ShortMidlinePreviewError half_gain = estimate_short_midline_preview_error(
        positive_mid, 3, 5, 80.0f, 8, 0.5f);
    assert(half_gain.extrapolated);
    assert(half_gain.lateral_error_px == 14.0f);

    const ShortMidlinePreviewError enough_points = estimate_short_midline_preview_error(
        positive_mid, 3, 2, 80.0f, 8, 1.0f);
    assert(!enough_points.extrapolated);

    const float single_mid[][2] = {{92.0f, 0.0f}};
    assert(!estimate_short_midline_preview_error(single_mid, 1, 5, 80.0f, 8, 1.0f).extrapolated);
    assert(!estimate_short_midline_preview_error(nullptr, 0, 5, 80.0f, 8, 1.0f).extrapolated);

    const ShortMidlinePreviewError one_layer_short = estimate_short_midline_preview_error(
        positive_mid, 3, 3, 80.0f, 8, 1.0f);
    assert(one_layer_short.extrapolated);
    assert(one_layer_short.lateral_error_px == 12.0f);
    return 0;
}
