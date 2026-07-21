#pragma once

struct ShiziSearchWindow
{
    bool active;
    int distance;
    int confirm_count;
};

inline void update_shizi_search_window(ShiziSearchWindow &window,
                                        bool candidate,
                                        int encoder_distance,
                                        int confirm_frames,
                                        int window_distance)
{
    if(window.active)
    {
        if(encoder_distance >= 0)
        {
            window.distance += encoder_distance;
        }

        window.confirm_count = 0;
        if(window.distance < window_distance)
        {
            return;
        }

        window.active = false;
        window.distance = 0;
        if(candidate)
        {
            window.confirm_count = 1;
        }
        return;
    }

    if(!candidate)
    {
        window.confirm_count = 0;
        return;
    }

    ++window.confirm_count;
    if(window.confirm_count >= confirm_frames)
    {
        window.active = true;
        window.distance = 0;
        window.confirm_count = 0;
    }
}

inline int select_shizi_search_start_row(bool window_active,
                                         int normal_start_row,
                                         int shizi_start_row)
{
    return window_active ? shizi_start_row : normal_start_row;
}
