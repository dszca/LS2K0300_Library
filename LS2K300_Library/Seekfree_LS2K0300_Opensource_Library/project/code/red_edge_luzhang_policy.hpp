#pragma once

static constexpr int kLuzhangRedMinY = 30;
static constexpr int kRedEdgeTaskBlockMinY = 5;

static inline bool should_enter_luzhang_for_red_edge_connection(bool red_edge_connected,
                                                                  bool podao_active,
                                                                  bool luzhang_active,
                                                                  bool luzhang_cooling_down)
{
    return red_edge_connected && !podao_active && !luzhang_active && !luzhang_cooling_down;
}

static inline bool should_block_red_task_for_red_edge_connection(bool red_edge_connected)
{
    return red_edge_connected; // 红色贴边直接进入路障前也必须屏蔽红色识别和减速
}

static inline bool is_luzhang_red_y_allowed(int red_y)
{
    return red_y >= kLuzhangRedMinY;
}

static inline bool is_red_edge_task_block_y_allowed(int red_y)
{
    return red_y >= kRedEdgeTaskBlockMinY;
}
