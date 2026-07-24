#pragma once

struct LuzhangTriggerDecision
{
    bool trigger;
    int direction;
};

static constexpr int kLuzhangDirectionRight = 1;  // 右绕
static constexpr int kLuzhangDirectionLeft = -1;  // 左绕
static constexpr int kLuzhangWidthMaxExclusive = 35; // 路障几何判据只接受路宽小于 35
static constexpr int kLuzhangInitialErrorOffsetDistance = 4000; // 路障确认后的反向误差保持里程
static constexpr float kLuzhangInitialErrorOffsetPx = 15.0f; // 路障初段向避障方向叠加的误差
static constexpr int kLuzhangRecognitionCooldownDistance = 5000; // 红色识别触发后禁止新路障入口的里程

static inline LuzhangTriggerDecision evaluate_luzhang_trigger(bool left_preview_edge_available,
                                                               bool right_preview_edge_available,
                                                               bool red_slowdown_component_detected,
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
       !red_slowdown_component_detected || class_prepare_active || class_task_active ||
       preview_edge_delta >= kLuzhangWidthMaxExclusive ||
       preview_edge_delta <= -kLuzhangWidthMaxExclusive)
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

static inline float apply_luzhang_initial_error_offset(int luzhang_state,
                                                        int luzhang_distance,
                                                        int luzhang_direction,
                                                        float base_error_px)
{
    if(luzhang_state != 0 &&
       luzhang_distance < kLuzhangInitialErrorOffsetDistance &&
       luzhang_direction != 0)
    {
        return base_error_px + static_cast<float>(luzhang_direction) * kLuzhangInitialErrorOffsetPx;
    }
    return base_error_px;
}

static inline bool is_red_task_blocked_by_luzhang(int luzhang_state)
{
    return luzhang_state != 0;
}

static inline bool is_luzhang_detection_allowed_for_roundabout(int roundabout_state)
{
    return roundabout_state == 0;
}

static inline bool is_luzhang_detection_blocked_after_recognition(bool cooldown_active,
                                                                    int cooldown_distance)
{
    return cooldown_active && cooldown_distance < kLuzhangRecognitionCooldownDistance;
}
