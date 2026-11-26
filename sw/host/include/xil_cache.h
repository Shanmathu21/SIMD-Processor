/* host stand-in: a PC has no DMA, so cache maintenance does nothing */
#ifndef XIL_CACHE_H
#define XIL_CACHE_H
#include "xil_types.h"
static inline void Xil_DCacheFlushRange(UINTPTR adr, unsigned int len)      { (void)adr; (void)len; }
static inline void Xil_DCacheInvalidateRange(UINTPTR adr, unsigned int len) { (void)adr; (void)len; }
static inline void Xil_DCacheFlush(void)      {}
static inline void Xil_DCacheInvalidate(void) {}
static inline void Xil_DCacheEnable(void)     {}
static inline void Xil_DCacheDisable(void)    {}
#endif
