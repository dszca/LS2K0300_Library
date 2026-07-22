#pragma once

static inline bool should_enter_luzhang_for_red_edge_connection(bool red_edge_connected,
                                                                  bool podao_active,
                                                                  bool luzhang_active,
                                                                  bool luzhang_cooling_down)
{
    return red_edge_connected && !podao_active && !luzhang_active && !luzhang_cooling_down;
}
