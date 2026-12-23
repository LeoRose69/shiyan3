/* 临时验证桩: MinGW sched.h 替身 (仅演示版编译验证用) */
#pragma once
#ifndef SCHED_OTHER
#define SCHED_OTHER 0
#endif
#ifndef SCHED_FIFO
#define SCHED_FIFO 1
#endif
struct sched_param { int sched_priority; };
static inline int sched_get_priority_max(int) { return 1; }
static inline int sched_setscheduler(int, int, const struct sched_param*) { return 0; }
