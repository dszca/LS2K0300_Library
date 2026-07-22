#pragma once

struct PodaoTriggerCooldown
{
    bool active;
    int distance;
};

static inline void update_podao_trigger_cooldown(PodaoTriggerCooldown& cooldown,
                                                  int encoder_distance,
                                                  int cooldown_distance)
{
    if(!cooldown.active)
    {
        return;
    }
    if(encoder_distance > 0)
    {
        cooldown.distance += encoder_distance;
    }
    if(cooldown.distance >= cooldown_distance)
    {
        cooldown.active = false;
        cooldown.distance = 0;
    }
}
