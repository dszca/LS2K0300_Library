#ifndef PID_SELECT_H
#define PID_SELECT_H

#include "pid.h"
#include "pid_fuzzy.h"

// 0: 常规 PID, 1: 模糊 PID
#ifndef USE_FUZZY_PID
#define USE_FUZZY_PID 0
#endif

#if USE_FUZZY_PID
#define incremental_pid fuzzy_pid
#endif

#endif
