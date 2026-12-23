/* 临时验证: 若平台缺 clock_nanosleep, 用 nanosleep 近似实现 (仅本机验证) */
#pragma once
#include <time.h>
#include <unistd.h>
#ifndef TIMER_ABSTIME
#define TIMER_ABSTIME 1
#endif
#ifdef VERIFY_NO_CLOCK_NANOSLEEP
static inline int clock_nanosleep(clockid_t clk, int flags, const struct timespec* req, struct timespec* rem) {
    if (flags & TIMER_ABSTIME) {
        struct timespec now; clock_gettime(clk, &now);
        long ns = (long)((req->tv_sec - now.tv_sec) * 1000000000L + (req->tv_nsec - now.tv_nsec));
        if (ns <= 0) return 0;
        struct timespec slp; slp.tv_sec = ns / 1000000000L; slp.tv_nsec = ns % 1000000000L;
        return nanosleep(&slp, rem);
    }
    return nanosleep(req, rem);
}
#endif
