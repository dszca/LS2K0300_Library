#pragma once

struct LuzhangTriggerDecision
{
    bool trigger;
    int direction;
};

static constexpr int kLuzhangDirectionRight = 1;  // 右绕
static constexpr int kLuzhangDirectionLeft = -1;  // 左绕

static inline LuzhangTriggerDecision evaluate_luzhang_trigger(bool left_preview_edge_available,
                                                               bool right_preview_edge_available,
                                                               bool class_prepare_active,
                                                               bool class_task_active,
                                                               int left_preview_x,
                                                               int right_preview_x,
                                                               int ifzhi_L,
                                                               int ifzhi_R)
{
    const LuzhangTriggerDecision rejected = {false, 0};
    const long long preview_edge_delta = static_cast<long long>(left_preview_x) -
                                         static_cast<long long>(right_preview_x);
    if(!left_preview_edge_available || !right_preview_edge_available ||
       class_prepare_active || class_task_active ||
       preview_edge_delta > 30 || preview_edge_delta < -30)
    {
        return rejected;
    }

    if(ifzhi_L == 1 && ifzhi_R == 0)
    {
        return {true, kLuzhangDirectionLeft}; // 右边线有拐点，右侧路障，沿左边线绕行
    }
    if(ifzhi_L == 0 && ifzhi_R == 1)
    {
        return {true, kLuzhangDirectionRight}; // 左边线有拐点，左侧路障，沿右边线绕行
    }
    return rejected;
}

static inline bool is_red_task_blocked_by_luzhang(int luzhang_state)
{
    return luzhang_state != 0;
}
