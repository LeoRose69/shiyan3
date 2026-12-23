/* 临时验证桩: MinGW 没有 sys/mman.h 时的替身 */
#pragma once
#ifndef MCL_CURRENT
#define MCL_CURRENT 0x01
#endif
#ifndef MCL_FUTURE
#define MCL_FUTURE 0x02
#endif
static inline int mlockall(int) { return 0; }
