#pragma once

struct ZebraRaoxingStopState
{
    bool armed;
    int count;
    int last_detour_mode;
    bool stop;
};

struct ZebraElementStopConfig
{
    bool shizi_enabled;
    bool yuanhuan_enabled;
};

static inline bool should_stop_after_zebra_for_element(int zebra_count,
                                                       bool shizi_active,
                                                       bool yuanhuan_active,
                                                       const ZebraElementStopConfig& config)
{
    if(zebra_count < 2)
    {
        return false;
    }
    return (config.shizi_enabled && shizi_active) ||
           (config.yuanhuan_enabled && yuanhuan_active);
}

static inline void update_zebra_raoxing_stop_state(ZebraRaoxingStopState& state,
                                                    int zebra_count,
                                                    int detour_mode,
                                                    int stop_threshold)
{
    if(zebra_count < 2)
    {
        state.armed = false;
        state.count = 0;
        state.last_detour_mode = detour_mode;
        state.stop = false;
        return;
    }

    if(!state.armed)
    {
        state.armed = true;
        state.last_detour_mode = detour_mode;
        return;
    }

    const int safe_threshold = (stop_threshold > 0) ? stop_threshold : 1;
    if(detour_mode != 0 && detour_mode != state.last_detour_mode)
    {
        state.count++;
        if(state.count >= safe_threshold)
        {
            state.stop = true;
        }
    }
    state.last_detour_mode = detour_mode;
}
