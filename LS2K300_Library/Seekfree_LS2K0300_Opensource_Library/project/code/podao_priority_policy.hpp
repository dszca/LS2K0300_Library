#pragma once

inline bool is_podao_entry_allowed_at_highest_priority(bool podao_enabled,
                                                        bool tof_available)
{
    return podao_enabled && tof_available;
}

inline bool should_clear_non_podao_states_on_entry(int previous_podao_state,
                                                    int next_podao_state)
{
    return previous_podao_state == 0 && next_podao_state != 0;
}
