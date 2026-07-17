#include <cassert>
#include <cstdio>

#include <opencv2/opencv.hpp>

#include "red_boundary_trigger.hpp"

struct RedBoundaryImageCase
{
    const char* path;
    int minimum_ground_max_y;
};

int main(int argc, char** argv)
{
    assert(argc == 3);

    const RedBoundaryImageCase cases[] = {
        {argv[1], 60},
        {argv[2], 60},
    };
    const RedBoundaryScanConfig scan = {50, 110, 90, 0, 110, 90, 90, 512, 18};

    for(const RedBoundaryImageCase& image_case : cases)
    {
        const cv::Mat full = cv::imread(image_case.path, cv::IMREAD_COLOR);
        assert(!full.empty());

        cv::Mat frame160;
        cv::resize(full, frame160, cv::Size(160, 120), 0, 0, cv::INTER_AREA);

        RedBoundaryContour contour = {};
        assert(find_first_red_component_boundary_bgr(frame160, scan, &contour));
        assert(contour.closed);
        assert(contour.point_count >= 18);
        assert(contour.column_count >= 7);
        if(contour.max_y < image_case.minimum_ground_max_y)
        {
            std::fprintf(stderr,
                         "wrong component for %s: max_y=%d, expected >= %d\\n",
                         image_case.path,
                         contour.max_y,
                         image_case.minimum_ground_max_y);
            assert(false);
        }
    }
    return 0;
}
