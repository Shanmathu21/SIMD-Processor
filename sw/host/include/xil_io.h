/* host stand-in: register reads / writes go to the C model in simd_host.c */
#ifndef XIL_IO_H
#define XIL_IO_H
#include "xil_types.h"
uint32_t Xil_In32(UINTPTR addr);
void     Xil_Out32(UINTPTR addr, uint32_t value);
#endif
