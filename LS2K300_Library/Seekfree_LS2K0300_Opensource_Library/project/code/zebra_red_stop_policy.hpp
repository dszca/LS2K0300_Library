#pragma once

inline int classification_detour_mode(bool detour_enabled, int big_class)
{
    if(!detour_enabled)
    {
        return 0;
    }
    if(big_class == 0)
    {
        return 1;
    }
    if(big_class == 1)
    {
        return 2;
    }
    return 0;
}

inline bool is_red_slowdown_enabled_for_zebra(bool manual_enable, int zebra_count)
{
    return manual_enable || zebra_count > 2;
}

inline bool should_latch_zebra_first_recognition_stop(int zebra_count,
                                                       bool already_stopped,
                                                       bool recognition_threshold_reached)
{
    return zebra_count > 2 &&
           !already_stopped &&
           recognition_threshold_reached;
}
