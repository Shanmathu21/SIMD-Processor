/* ==========================================================================
 * mm_accel.h - register map of the matrix-multiply accelerator (ctrl_regs)
 * Matches rtl/mm_axil_regs.v.
 * ========================================================================== */
#ifndef MM_ACCEL_H
#define MM_ACCEL_H

#include <stdint.h>
#include "xil_io.h"

/* Base address of ctrl_regs: copy it from the Vivado Address Editor
 * (create_mm_bd.tcl prints it, e.g. 0x43C00000 or 0x40000000).            */
#ifndef MM_BASE
#define MM_BASE            0x43C00000u
#endif

#define MM_CTRL            0x00u   /* W   bit0 START                        */
#define MM_STATUS          0x04u   /* R   see MM_ST_*                       */
#define MM_IRQ_EN          0x08u   /* RW  bit0                              */
#define MM_IRQ_STAT        0x0Cu   /* RW1C bit0 pending                     */
#define MM_DIM_M           0x10u
#define MM_DIM_N           0x14u
#define MM_DIM_K           0x18u
#define MM_A_BASE          0x1Cu   /* BRAM row of A (0..511)                */
#define MM_B_BASE          0x20u
#define MM_C_BASE          0x24u
#define MM_OPTIONS         0x28u   /* MM_OPT_*                              */
#define MM_LOAD_DEST       0x2Cu   /* 0 = Matrix A BRAM, 1 = Matrix B BRAM  */
#define MM_LOAD_ADDR       0x30u   /* write re-arms the stream loader       */
#define MM_LOAD_COUNT      0x34u
#define MM_UNLOAD_ADDR     0x38u
#define MM_UNLOAD_ROWS     0x3Cu   /* write starts the C stream to the DMA  */
#define MM_CYCLES          0x40u
#define MM_INFO            0x44u   /* 0x4D080200 = 'M', N=8, depth 512      */

#define MM_ST_BUSY         (1u << 0)
#define MM_ST_DONE         (1u << 1)
#define MM_ST_SAT          (1u << 2)
#define MM_ST_ERR          (1u << 3)
#define MM_ST_UNLOAD_BUSY  (1u << 4)

#define MM_OPT_Q15         (1u << 0)   /* round, >>15, saturate (Q15 result) */
#define MM_OPT_TA          (1u << 1)   /* A is stored transposed (KxM)       */

#define MM_LANES           8           /* int16 values per BRAM row          */
#define MM_BRAM_ROWS       512

static inline void     mm_wr(uint32_t off, uint32_t v) { Xil_Out32(MM_BASE + off, v); }
static inline uint32_t mm_rd(uint32_t off)             { return Xil_In32(MM_BASE + off); }

#endif
