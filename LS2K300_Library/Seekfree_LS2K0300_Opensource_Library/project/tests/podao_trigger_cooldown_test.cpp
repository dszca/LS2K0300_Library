#include <cassert>

#include "podao_trigger_cooldown.hpp"

int main()
{
    PodaoTriggerCooldown cooldown = {true, 9999};
    update_podao_trigger_cooldown(cooldown, 1, 10000);
    assert(!cooldown.active);
    assert(cooldown.distance == 0);

    cooldown = {true, 100};
    update_podao_trigger_cooldown(cooldown, -5, 10000);
    assert(cooldown.active);
    assert(cooldown.distance == 100);

    return 0;
}
