# 十字初段误差限幅 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在十字前 3000 编码器里程的上移搜线阶段将最终横向误差限制为正负 5 像素。

**Architecture:** 新增一个无硬件依赖的限幅头文件，使坡道和十字初段共享相同的对称限幅实现。`image.cpp` 按现有误差链顺序先处理圆环与坡道，再在本帧实际执行十字上移重搜时施加最终限幅，其他状态直接返回原误差。

**Tech Stack:** C++17、`assert`、现有 CMake 交叉编译工程。

---

### Task 1: 十字初段误差限幅

**Files:**
- Create: `LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/code/track_error_limit.hpp`
- Create: `LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/tests/shizi_initial_error_limit_test.cpp`
- Modify: `LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/code/image.cpp:315-316,1555-1601,3096-3111`

- [ ] **Step 1: Write the failing test**

```cpp
#include <cassert>
#include "track_error_limit.hpp"

int main()
{
    assert(apply_shizi_initial_error_limit(1, 2999, true, 12.0f, 5.0f) == 5.0f);
    assert(apply_shizi_initial_error_limit(1, 2999, false, 12.0f, 5.0f) == 12.0f);
    assert(apply_shizi_initial_error_limit(1, 2999, -12.0f, 5.0f) == -5.0f);
    assert(apply_shizi_initial_error_limit(1, 2999, 4.0f, 5.0f) == 4.0f);
    assert(apply_shizi_initial_error_limit(1, 3000, 12.0f, 5.0f) == 12.0f);
    assert(apply_shizi_initial_error_limit(0, 100, -12.0f, 5.0f) == -12.0f);
    assert(apply_shizi_initial_error_limit(1, 100, 12.0f, 0.0f) == 12.0f);
}
```

- [ ] **Step 2: Run the test and verify it fails because the header does not exist**

Run: `g++ -std=c++17 -Wall -Wextra -Werror tests/shizi_initial_error_limit_test.cpp -Icode -o /tmp/shizi_initial_error_limit_test && /tmp/shizi_initial_error_limit_test`

Expected: compilation fails with `track_error_limit.hpp: No such file or directory`.

- [ ] **Step 3: Implement the reusable limit helper and connect it to `image.cpp`**

```cpp
inline float clamp_tracking_error_abs(float error_px, float max_abs_error_px)
{
    if(max_abs_error_px <= 0.0f) return error_px;
    if(error_px > max_abs_error_px) return max_abs_error_px;
    if(error_px < -max_abs_error_px) return -max_abs_error_px;
    return error_px;
}

inline float apply_shizi_initial_error_limit(int shizi_state, int distance, bool initial_rescan_active, float error_px, float max_abs_error_px)
{
    return (shizi_state == 1 && distance < 3000 && initial_rescan_active)
        ? clamp_tracking_error_abs(error_px, max_abs_error_px)
        : error_px;
}
```

Add `g_shizi_initial_error_limit_px = 5.0f`, call the shared clamp from `apply_podao_error_limit`, and run the final image error through `apply_shizi_initial_error_limit` after the existing constraints.

- [ ] **Step 4: Run the regression test and rebuild the target**

Run: `g++ -std=c++17 -Wall -Wextra -Werror tests/shizi_initial_error_limit_test.cpp -Icode -o /tmp/shizi_initial_error_limit_test && /tmp/shizi_initial_error_limit_test`

Expected: exit code 0.

Run: `cmake --build out -j2`

Expected: the configured target compiles successfully without modifying deployment state.

- [ ] **Step 5: Commit**

```bash
git add docs/superpowers/specs/2026-07-21-shizi-initial-error-limit-design.md \
  docs/superpowers/plans/2026-07-21-shizi-initial-error-limit.md \
  LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/code/track_error_limit.hpp \
  LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/tests/shizi_initial_error_limit_test.cpp \
  LS2K300_Library/Seekfree_LS2K0300_Opensource_Library/project/code/image.cpp
git commit -m "feat: limit tracking error during initial cross segment"
```
