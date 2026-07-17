# Red Boundary Trigger Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Trigger red-block slowdown and classification ROI from one closed RGB-red component boundary, without requiring a white-red-red transition.

**Architecture:** Add a small header-only RGB boundary scanner that finds the first red boundary pixel in the existing scan order and closes that component with an eight-neighbor Moore contour trace. `image.cpp` converts its contour into the existing `RedTriggerComponent`, preserves road-edge rejection, and applies the existing 4-column slowdown and 7-column recognition thresholds.

**Tech Stack:** C++17, OpenCV `cv::Mat`, existing `RedTriggerComponent`, host `g++` and OpenCV 4 test build.

---

### Task 1: Write a failing real-image regression test

**Files:**
- Create: `project/tests/red_boundary_trigger_image_test.cpp`
- Create later: `project/code/red_boundary_trigger.hpp`

- [ ] **Step 1: Write the failing test**

```cpp
#include <cassert>
#include <opencv2/opencv.hpp>

#include "red_boundary_trigger.hpp"

int main(int argc, char** argv)
{
    assert(argc == 2);
    const cv::Mat full = cv::imread(argv[1], cv::IMREAD_COLOR);
    assert(!full.empty());

    cv::Mat frame160;
    cv::resize(full, frame160, cv::Size(160, 120), 0, 0, cv::INTER_AREA);

    const RedBoundaryScanConfig scan = {50, 110, 90, 0, 110, 90, 90, 512, 18};
    RedBoundaryContour contour = {};
    assert(find_first_red_component_boundary_bgr(frame160, scan, &contour));
    assert(contour.closed);
    assert(contour.point_count >= 18);
    assert(contour.min_x <= 73);
    assert(contour.max_x >= 86);
    assert(contour.max_y >= 65);
    assert(contour.column_count >= 4);
    assert(contour.column_count >= 7);
    return 0;
}
```

- [ ] **Step 2: Verify RED**

Run:

```bash
g++ -std=c++17 -Iproject/code $(pkg-config --cflags opencv4) \
  project/tests/red_boundary_trigger_image_test.cpp \
  -o /tmp/red_boundary_trigger_image_test $(pkg-config --libs opencv4)
```

Expected: compilation fails with `red_boundary_trigger.hpp: No such file or directory`.

### Task 2: Add the RGB eight-neighbor boundary scanner

**Files:**
- Create: `project/code/red_boundary_trigger.hpp`
- Test: `project/tests/red_boundary_trigger_image_test.cpp`

- [ ] **Step 1: Add the public structs and function**

```cpp
#pragma once

#include <opencv2/core.hpp>

struct RedBoundaryScanConfig
{
    int x_min;
    int x_max;
    int start_y;
    int min_y;
    int red_r_min;
    int red_g_max;
    int red_b_max;
    int max_points;
    int min_closed_points;
};

struct RedBoundaryContour
{
    bool valid;
    bool closed;
    int point_count;
    int min_x;
    int max_x;
    int min_y;
    int max_y;
    int column_count;
    int x[512];
    int y[512];
};

static inline bool find_first_red_component_boundary_bgr(const cv::Mat& src_bgr,
                                                          const RedBoundaryScanConfig& cfg,
                                                          RedBoundaryContour* contour);
```

- [ ] **Step 2: Add exact RGB and outer-boundary predicates**

```cpp
static inline bool red_boundary_is_rgb_red(const cv::Mat& image, int x, int y,
                                           const RedBoundaryScanConfig& cfg)
{
    if(image.empty() || x < 0 || x >= image.cols || y < 0 || y >= image.rows)
    {
        return false;
    }
    const cv::Vec3b& p = image.at<cv::Vec3b>(y, x);
    return p[2] >= cfg.red_r_min && p[1] <= cfg.red_g_max && p[0] <= cfg.red_b_max;
}

static inline bool red_boundary_is_outer_pixel(const cv::Mat& image, int x, int y,
                                                const RedBoundaryScanConfig& cfg)
{
    static constexpr int dx[8] = {1, 1, 0, -1, -1, -1, 0, 1};
    static constexpr int dy[8] = {0, 1, 1, 1, 0, -1, -1, -1};
    if(!red_boundary_is_rgb_red(image, x, y, cfg)) return false;
    for(int dir = 0; dir < 8; ++dir)
    {
        if(!red_boundary_is_rgb_red(image, x + dx[dir], y + dy[dir], cfg)) return true;
    }
    return false;
}
```

- [ ] **Step 3: Implement the scanner**

```cpp
static inline int red_boundary_clip(int value, int low, int high)
{
    return value < low ? low : (value > high ? high : value);
}

static inline int red_boundary_dir(int from_x, int from_y, int to_x, int to_y)
{
    static constexpr int dx[8] = {1, 1, 0, -1, -1, -1, 0, 1};
    static constexpr int dy[8] = {0, 1, 1, 1, 0, -1, -1, -1};
    for(int dir = 0; dir < 8; ++dir)
    {
        if(to_x - from_x == dx[dir] && to_y - from_y == dy[dir]) return dir;
    }
    return -1;
}

static inline bool find_first_red_component_boundary_bgr(const cv::Mat& src_bgr,
                                                          const RedBoundaryScanConfig& cfg,
                                                          RedBoundaryContour* contour)
{
    static constexpr int dx[8] = {1, 1, 0, -1, -1, -1, 0, 1};
    static constexpr int dy[8] = {0, 1, 1, 1, 0, -1, -1, -1};
    if(contour == nullptr) return false;
    *contour = {};
    if(src_bgr.empty() || src_bgr.cols <= 2 || src_bgr.rows <= 2) return false;

    const int x0 = red_boundary_clip(cfg.x_min, 0, src_bgr.cols - 1);
    const int x1 = red_boundary_clip(cfg.x_max, x0, src_bgr.cols - 1);
    const int y0 = red_boundary_clip(cfg.start_y, 0, src_bgr.rows - 1);
    const int y1 = red_boundary_clip(cfg.min_y, 0, y0);
    int seed_x = -1;
    int seed_y = -1;
    int back_x = -1;
    int back_y = -1;
    for(int x = x0; x <= x1 && seed_x < 0; ++x)
    {
        for(int y = y0; y >= y1; --y)
        {
            if(!red_boundary_is_outer_pixel(src_bgr, x, y, cfg)) continue;
            for(int dir = 0; dir < 8; ++dir)
            {
                if(!red_boundary_is_rgb_red(src_bgr, x + dx[dir], y + dy[dir], cfg))
                {
                    seed_x = x;
                    seed_y = y;
                    back_x = x + dx[dir];
                    back_y = y + dy[dir];
                    break;
                }
            }
            if(seed_x >= 0) break;
        }
    }
    if(seed_x < 0) return false;

    const int max_points = red_boundary_clip(cfg.max_points, 1, 512);
    const int min_closed_points = cfg.min_closed_points > 1 ? cfg.min_closed_points : 1;
    int px = seed_x;
    int py = seed_y;
    for(int count = 0; count < max_points; ++count)
    {
        contour->x[count] = px;
        contour->y[count] = py;
        contour->point_count = count + 1;
        const int back_dir = red_boundary_dir(px, py, back_x, back_y);
        if(back_dir < 0) return false;
        int next_dir = -1;
        for(int step = 1; step <= 8; ++step)
        {
            const int dir = (back_dir + step) % 8;
            if(red_boundary_is_rgb_red(src_bgr, px + dx[dir], py + dy[dir], cfg))
            {
                next_dir = dir;
                back_x = px + dx[(dir + 7) % 8];
                back_y = py + dy[(dir + 7) % 8];
                break;
            }
        }
        if(next_dir < 0) return false;
        px += dx[next_dir];
        py += dy[next_dir];
        if(contour->point_count >= min_closed_points && px == seed_x && py == seed_y)
        {
            contour->closed = true;
            break;
        }
    }
    if(!contour->closed) return false;

    contour->min_x = contour->max_x = contour->x[0];
    contour->min_y = contour->max_y = contour->y[0];
    for(int i = 0; i < contour->point_count; ++i)
    {
        if(contour->x[i] < contour->min_x) contour->min_x = contour->x[i];
        if(contour->x[i] > contour->max_x) contour->max_x = contour->x[i];
        if(contour->y[i] < contour->min_y) contour->min_y = contour->y[i];
        if(contour->y[i] > contour->max_y) contour->max_y = contour->y[i];
    }
    contour->column_count = contour->max_x - contour->min_x + 1;
    contour->valid = contour->column_count > 0;
    return contour->valid;
}
```

- [ ] **Step 4: Verify GREEN**

Run:

```bash
g++ -std=c++17 -Iproject/code $(pkg-config --cflags opencv4) \
  project/tests/red_boundary_trigger_image_test.cpp \
  -o /tmp/red_boundary_trigger_image_test $(pkg-config --libs opencv4) && \
/tmp/red_boundary_trigger_image_test /mnt/hgfs/temp/2026_07_15_19_54_32_Image.bmp
```

Expected: exit code `0`.

- [ ] **Step 5: Commit the scanner test and implementation**

```bash
git add project/code/red_boundary_trigger.hpp project/tests/red_boundary_trigger_image_test.cpp
git commit -m "feat: add RGB red boundary scanner"
```

### Task 3: Integrate the component boundary into the image pipeline

**Files:**
- Modify: `project/code/image.cpp:11`
- Modify: `project/code/image.cpp:5050-5825`
- Modify: `project/code/image.cpp:6118-6127`
- Test: `project/tests/red_boundary_trigger_image_test.cpp`
- Test: `project/tests/red_trigger_component_mapping_test.cpp`

- [ ] **Step 1: Add `find_red_boundary_trigger_component` beside the current contour helper**

The adapter must configure and call the new scanner:

```cpp
const RedBoundaryScanConfig boundary_scan = {
    clip(scan_cfg.scan_x_min, 0, src_bgr.cols - 1),
    clip(scan_cfg.scan_x_max, 0, src_bgr.cols - 1),
    clip(scan_cfg.scan_start_y, 0, src_bgr.rows - 1),
    0,
    RED_PURE_R_MIN,
    RED_PURE_G_MAX,
    RED_PURE_B_MAX,
    kRedBoundaryTraceMaxPoints,
    kRedBoundaryTraceMinPoints
};
RedBoundaryContour contour = {};
if(!find_first_red_component_boundary_bgr(src_bgr, boundary_scan, &contour)) return false;
```

For every contour point, preserve the existing road-edge rejection call and
accumulate `upper_by_x` and `lower_by_x`. Reuse
`select_red_upper_envelope_run` and `fit_red_edge_line_from_points` to create
the upper edge. Populate the component lower endpoints from the matching
`lower_by_x` values and populate `area` with the upper-run point count.

- [ ] **Step 2: Replace the white-red-red call chain**

Replace the two-stage `find_red_binary_edge_trigger_components` plus
`find_red_edge_line_trigger_component` block with:

```cpp
RedTriggerComponent red_component = {false, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
find_red_boundary_trigger_component(frame2, scan_160, &red_component);
if(red_component.valid &&
   red_component.area >= RED_EDGE_SLOWDOWN_MIN_POINTS &&
   red_component.maxy >= RED_EDGE_SLOWDOWN_Y_MIN)
{
    slowdown_comp = red_component;
}
if(red_component.valid &&
   red_component.area >= RED_EDGE_TRIGGER_MIN_POINTS &&
   red_component.maxy >= RED_EDGE_TRIGGER_Y_MIN)
{
    trigger_comp = red_component;
}
```

Delete `RED_WHITE_BG_MIN`, `is_white_red_red_transition_point_bgr`, and
`find_red_binary_edge_trigger_components` after `rg` confirms no callers.
Do not alter RGB thresholds, road-edge rejection, ROI geometry, or HSV mode.

- [ ] **Step 3: Run focused regression tests**

Run:

```bash
g++ -std=c++17 -Iproject/code $(pkg-config --cflags opencv4) \
  project/tests/red_boundary_trigger_image_test.cpp \
  -o /tmp/red_boundary_trigger_image_test $(pkg-config --libs opencv4) && \
/tmp/red_boundary_trigger_image_test /mnt/hgfs/temp/2026_07_15_19_54_32_Image.bmp

g++ -std=c++17 -Iproject/code project/tests/red_trigger_component_mapping_test.cpp \
  -o /tmp/red_trigger_component_mapping_test && /tmp/red_trigger_component_mapping_test
```

Expected: both commands exit `0`.

- [ ] **Step 4: Build locally without deployment upload**

Run:

```bash
cmake --build project/out -j2
```

Expected: target `project` links successfully. Do not run `project/user/build.sh`,
because that script uploads the binary to the vehicle.

- [ ] **Step 5: Commit the integration**

```bash
git add project/code/image.cpp project/code/red_boundary_trigger.hpp project/tests/red_boundary_trigger_image_test.cpp
git commit -m "feat: trigger red detection from component boundary"
```
