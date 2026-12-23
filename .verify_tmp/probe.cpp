#include <time.h>
int main(){struct timespec ts={0,0}; struct timespec now; clock_gettime(CLOCK_MONOTONIC,&now); return clock_nanosleep(CLOCK_MONOTONIC,0,&ts,0);}
