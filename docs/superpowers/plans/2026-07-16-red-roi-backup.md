# Red ROI Backup Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Save the first valid affine-normalized red ROI instead of a complete camera frame, without changing detection, display, or classifier behavior.

**Architecture:** `build_red_roi_from_component()` already creates the exact ROI shown by the recognition quadrilateral and passes it to `cache_red_roi_buffers()` as `roi_src`. The backup block will write that existing argument once, retaining its retry-on-failure guard; the 48x48 cache and all later data flow stay untouched.

**Tech Stack:** C++17, OpenCV `cv::imwrite`, assertion-based standalone C++ source tests, CMake cross-compiled application build.

---

### Task 1: Capture the Required Backup Source in a Regression Test

**Files:**
- Create: `LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/tests/red_roi_backup_source_test.cpp`
- Test: `LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/tests/red_roi_backup_source_test.cpp`

- [ ] **Step 1: Write the failing test**

```cpp
#include <cassert>
#include <fstream>
#include <sstream>
#include <string>

static std::string read_file(const char* path)
{
    std::ifstream in(path);
    assert(in.good());
    std::ostringstream buffer;
    buffer << in.rdbuf();
    return buffer.str();
}

static std::string between(const std::string& text, const char* begin, const char* end)
{
    const size_t first = text.find(begin);
    assert(first != std::string::npos);
    const size_t last = text.find(end, first);
    assert(last != std::string::npos);
    return text.substr(first, last - first);
}

int main(int argc, char** argv)
{
    assert(argc == 2);
    const std::string source = read_file(argv[1]);
    const std::string backup = between(source,
                                       "#if SAVE_RED_TRIGGER_FULL_FRAME_ONCE",
                                       "#endif");

    assert(backup.find("cv::imwrite(RED_TRIGGER_FULL_FRAME_SAVE_PATH, roi_src)") != std::string::npos);
    assert(backup.find("full_frame_src") == std::string::npos);
    assert(backup.find("!roi_saved_once && !roi_src.empty()") != std::string::npos);
    assert(backup.find("roi_saved_once = save_ok ? 1 : 0") != std::string::npos);
    return 0;
}
```

- [ ] **Step 2: Run the test to verify it fails**

Run:

```bash
g++ -std=c++17 -Wall -Wextra -pedantic \
  LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/tests/red_roi_backup_source_test.cpp \
  -o /tmp/red_roi_backup_source_test && \
/tmp/red_roi_backup_source_test \
  LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/code/image.cpp
```

Expected: the executable aborts on the assertion for `cv::imwrite(..., roi_src)`, because the current implementation writes `*full_frame_src`.

### Task 2: Write the ROI Rather Than the Camera Frame

**Files:**
- Modify: `LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/code/image.cpp:525-531`
- Modify: `LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/code/image.cpp:5453-5465`
- Test: `LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/tests/red_roi_backup_source_test.cpp`

- [ ] **Step 1: Replace only the one-time backup block**

Keep the existing macro names and path for compatibility, but update their comments to describe an ROI backup. Replace the backup implementation with:

```cpp
#if SAVE_RED_TRIGGER_FULL_FRAME_ONCE
    static uint8_t roi_saved_once = 0;
    if(!roi_saved_once && !roi_src.empty())
    {
        const bool save_ok = cv::imwrite(RED_TRIGGER_FULL_FRAME_SAVE_PATH, roi_src);
        roi_saved_once = save_ok ? 1 : 0;
        printf("[ROI backup] red trigger ROI saved: %s, size=%dx%d, result=%s\\r\\n",
               RED_TRIGGER_FULL_FRAME_SAVE_PATH,
               roi_src.cols,
               roi_src.rows,
               save_ok ? "success" : "failure");
    }
#endif
```

Do not change the preceding `cv::resize`, `g_red_roi64_cache`, ROI preview state, trigger conditions, or save-path macro value.

- [ ] **Step 2: Run the focused regression test**

Run the command from Task 1, Step 2.

Expected: exit code `0`.

- [ ] **Step 3: Build the configured application without running the deployment script**

Run:

```bash
cmake --build LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/out --parallel 24
```

Expected: the configured project target links successfully. Do not run `project/user/build.sh`, because it deletes build output and uploads to the embedded target.

- [ ] **Step 4: Inspect the final patch**

Run:

```bash
git diff --check -- LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/code/image.cpp \
  LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/tests/red_roi_backup_source_test.cpp
git diff -- LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/code/image.cpp \
  LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/tests/red_roi_backup_source_test.cpp
```

Expected: no whitespace errors; the only functional change is saving `roi_src` once with retry-on-failure behavior.

- [ ] **Step 5: Commit the implementation**

```bash
git add \
  LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/code/image.cpp \
  LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/tests/red_roi_backup_source_test.cpp
git commit -m "fix: save red trigger ROI backup"
```
