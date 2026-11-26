/* host stand-in for the A9 global timer (PC wall clock, not board timing) */
#ifndef XTIME_L_H
#define XTIME_L_H
#include <stdint.h>
typedef uint64_t XTime;
void     XTime_GetTime(XTime *t);
uint64_t xtime_counts_per_second(void);
#define COUNTS_PER_SECOND (xtime_counts_per_second())
#endif
