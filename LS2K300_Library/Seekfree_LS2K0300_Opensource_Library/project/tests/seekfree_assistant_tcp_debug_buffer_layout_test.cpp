#include <cassert>

#include "seekfree_assistant_tcp_debug.hpp"

static_assert(sizeof(seekfree_assistant_tcp_debug::g_rgb565_copy) == sizeof(uint16) * 160 * 120,
              "160x120 RGB565 debug buffer must be tightly packed");

int main()
{
    return 0;
}
