# Separate Classification Detour Speed Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Give classification-driven left and right detours their own `55.0f` fixed-speed parameter while roadblock detours keep their existing independent setting.

**Architecture:** Keep speed priority and both state machines intact. Add one global tuning parameter in `image.cpp` and use it only in the existing classification left/right branch of `speed_juece()`. Add a lightweight source-structure regression test, matching the project's classification control tests, because `speed_juece()` depends on the full vehicle runtime and cannot be host-unit-tested in isolation.

**Tech Stack:** C++17, `<cassert>`, host `g++`, CMake cross-build.

---

### Task 1: Guard Independent Speed Selection

**Files:**
- Create: `LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/tests/class_detour_speed_test.cpp`
- Modify: `LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/code/image.cpp:301`
- Modify: `LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/code/image.cpp:4499`

- [ ] **Step 1: Write the failing source-structure test**

```cpp
#include <cassert>
#include <fstream>
#include <iostream>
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

static bool contains_between(const std::string& text,
                             std::size_t begin,
                             std::size_t end,
                             const char* pattern)
{
    const std::size_t found = text.find(pattern, begin);
    return found != std::string::npos && found < end;
}

int main(int argc, char** argv)
{
    assert(argc == 2);
    const std::string image_cpp = read_file(argv[1]);

    assert(image_cpp.find("float g_class_raoxing_fixed_speed = 55.0f;") != std::string::npos);

    const std::size_t roadblock_begin = image_cpp.find("else if(luzhang == 1)");
    const std::size_t class_begin = image_cpp.find("else if((g_task_mode == TASK_MODE_LEFT || g_task_mode == TASK_MODE_RIGHT)");
    const std::size_t cross_begin = image_cpp.find("else if(shizi == 1)");
    assert(roadblock_begin != std::string::npos);
    assert(class_begin != std::string::npos);
    assert(cross_begin != std::string::npos);

    assert(contains_between(image_cpp, roadblock_begin, class_begin,
                            "speed_act = g_luzhang_fixed_speed;"));
    assert(!contains_between(image_cpp, roadblock_begin, class_begin,
                             "speed_act = g_class_raoxing_fixed_speed;"));
    assert(contains_between(image_cpp, class_begin, cross_begin,
                            "speed_act = g_class_raoxing_fixed_speed;"));
    assert(!contains_between(image_cpp, class_begin, cross_begin,
                             "speed_act = g_luzhang_fixed_speed;"));

    std::cout << "class detour speed checks passed\n";
    return 0;
}
```

- [ ] **Step 2: Compile and run the test to verify it fails**

Run:

```bash
g++ -std=c++17 -Wall -Wextra -pedantic \
  LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/tests/class_detour_speed_test.cpp \
  -o /tmp/class_detour_speed_test
/tmp/class_detour_speed_test \
  LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/code/image.cpp
```

Expected: the executable aborts at the assertion for `g_class_raoxing_fixed_speed`, because the source still has no independent classification detour parameter.

- [ ] **Step 3: Add the parameter and route only classification detours to it**

In the fixed-speed parameter group, retain the existing roadblock declaration and add this line immediately after it:

```cpp
float g_class_raoxing_fixed_speed = 55.0f; // 识别左/右绕行固定速度（单位：编码器计数/控制周期）：仅在分类任务沿单边线绕行时使用，和路障绕行速度分开调参
```

In `speed_juece()`, leave the `else if(luzhang == 1)` assignment unchanged. In the immediately following `TASK_MODE_LEFT` / `TASK_MODE_RIGHT` branch, replace only the speed assignment and its comment with:

```cpp
speed_act = g_class_raoxing_fixed_speed; // 分类左/右绕行使用独立固定速度；圆环/十字内分类绕行也走同一速度
```

Do not change the branch conditions, `fuya_dutyL1` or `fuya_dutyR1` assignments, priority order, roadblock parameter value, or any state-machine logic.

- [ ] **Step 4: Recompile and run the regression test**

Run:

```bash
g++ -std=c++17 -Wall -Wextra -pedantic \
  LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/tests/class_detour_speed_test.cpp \
  -o /tmp/class_detour_speed_test
/tmp/class_detour_speed_test \
  LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/code/image.cpp
```

Expected: exit code `0` and `class detour speed checks passed`.

- [ ] **Step 5: Inspect the focused diff before staging**

Run:

```bash
git diff -- LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/code/image.cpp \
  LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/tests/class_detour_speed_test.cpp
git diff --check
```

Expected: the intended additions are the independent `55.0f` classification parameter, the one classification-branch assignment replacement, and the new regression test. Preserve all pre-existing user edits in `image.cpp`; do not stage that whole file without reviewing its other hunks.

### Task 2: Build And Commit The Focused Change

**Files:**
- Modify: `LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/code/image.cpp`
- Create: `LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/tests/class_detour_speed_test.cpp`

- [ ] **Step 1: Configure a target build without deployment**

Run from `LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/out`:

```bash
cmake ../user -DCMAKE_TOOLCHAIN_FILE=../user/cross.cmake -DUSE_NCNN_INFER=OFF
```

Expected: CMake completes configuration and writes build files. Do not run `user/build.sh`, because it clears the output directory and uploads to the vehicle.

- [ ] **Step 2: Build the target executable**

Run from `LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/out`:

```bash
cmake --build . --parallel "$(nproc)"
```

Expected: the project executable links successfully with no new compiler diagnostics from `image.cpp`.

- [ ] **Step 3: Confirm the production branches use distinct symbols**

Run:

```bash
rg -n -C 3 'speed_act = g_(luzhang|class_raoxing)_fixed_speed;' \
  LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/code/image.cpp
```

Expected: the `luzhang == 1` block contains `g_luzhang_fixed_speed`; the `TASK_MODE_LEFT` / `TASK_MODE_RIGHT` block contains `g_class_raoxing_fixed_speed`.

- [ ] **Step 4: Commit only the completed feature files**

First review the staged patch with:

```bash
git diff --cached --check
git diff --cached --stat
```

Then commit the two feature files only after staging just the new test and the two intended `image.cpp` hunks:

```bash
git commit -m "feat: separate classification detour speed"
```

Expected: the commit includes `class_detour_speed_test.cpp`, the new `g_class_raoxing_fixed_speed` declaration, and the classification-branch speed lookup; it excludes the existing unrelated `image.cpp` and `build.sh` edits.
