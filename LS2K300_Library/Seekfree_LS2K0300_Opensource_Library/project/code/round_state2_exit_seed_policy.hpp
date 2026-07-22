#pragma once

static constexpr int kRoundState2StraightExitDistance = 3000;

inline bool should_exit_round_state2_on_straight(int round_state,
                                                 int distance,
                                                 bool left_straight,
                                                 bool right_straight)
{
    return round_state == 2 &&
           distance > kRoundState2StraightExitDistance &&
           (left_straight || right_straight);
}

inline bool should_rescan_seed_pair(float left_seed_x,
                                    float right_seed_x,
                                    float minimum_gap)
{
    return left_seed_x >= right_seed_x ||
           (right_seed_x - left_seed_x) < minimum_gap;
}
