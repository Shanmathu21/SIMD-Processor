/* ==========================================================================
 * mm_accel.h - register map and helpers for the matrix-multiply accelerator
 *              VERSION 2 (outer product, 2 DMAs, 125 MHz)
 * Matches rtl/mm_axil_regs.v and scripts/create_mm_bd.tcl.
 *
 * Addresses (fixed in the block design):
 *   ctrl_regs  0x43C00000      AXI DMA 0 (A in on HP0, C out)  0x40400000
 *                              AXI DMA 1 (B in on HP2)         0x40410000
 *
 * The DMAs are driven directly through their registers (simple mode), so
 * this works with any Vitis BSP - no XAxiDma driver needed.
 * ========================================================================== */
#ifndef MM_ACCEL_H
#define MM_ACCEL_H

#include <stdint.h>
#include "xil_io.h"
#include "xil_types.h"

#ifndef MM_BASE
#define MM_BASE            0x43C00000u
#endif
#ifndef MM_DMA_A_BASE
#define MM_DMA_A_BASE      0x40400000u     /* DMA 0: MM2S -> Matrix A, S2MM <- Matrix C */
#endif
#ifndef MM_DMA_B_BASE
#define MM_DMA_B_BASE      0x40410000u     /* DMA 1: MM2S -> Matrix B                   */
#endif

/* ---------------------------------------------------------------- ctrl_regs */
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
#define MM_LOAD_B_ADDR     0x2Cu   /* write re-arms the B loader (DMA 1)    */
#define MM_LOAD_A_ADDR     0x30u   /* write re-arms the A loader (DMA 0)    */
#define MM_LOAD_A_COUNT    0x34u
#define MM_UNLOAD_ADDR     0x38u
#define MM_UNLOAD_ROWS     0x3Cu   /* write starts the C stream to DMA 0    */
#define MM_CYCLES          0x40u
#define MM_INFO            0x44u   /* 0x4D080200 = 'M', N=8, depth 512      */
#define MM_LOAD_B_COUNT    0x48u
#define MM_HWCFG           0x4Cu   /* {clock MHz[31:16], version[15:8]}     */
/* v2.2 program mode (instruction set: simd_isa.h) */
#define MM_PROG_CTRL       0x50u   /* W   bit0 RUN, bit1 ABORT              */
#define MM_PROG_STATUS     0x54u   /* R   MM_PS_*                           */
#define MM_PROG_PC         0x58u
#define MM_EXC_CAUSE       0x5Cu   /* EXC_* in simd_isa.h                   */
#define MM_EXC_PC          0x60u
#define MM_IMEM_DEPTH      0x64u   /* words of instruction memory, 0 = v2   */
#define MM_PROG_ENTRY      0x68u   /* v2.4: first instruction of RUN        */
#define MM_EVENT           0x6Cu   /* v2.7: W [7:0] add 1, [15:8] clear; R 8 x 4-bit counters */
#define MM_SIG_FLAGS       0x70u   /* v2.7: R / W1C, bit n set by SIGNAL n  */
#define MM_SIG_COUNT       0x74u   /* v2.7: SIGNALs since RUN               */
#define MM_IMEM            0x400u  /* + 4*i                                 */

#define MM_PS_RUNNING      (1u << 0)
#define MM_PS_DONE         (1u << 1)
#define MM_PS_FAULT        (1u << 2)
#define MM_PS_SAT          (1u << 3)
#define MM_PS_WAITING      (1u << 4)   /* v2.7: program is in a WAIT      */
#define MM_PS_DEPTH(ps)    (((ps) >> 5) & 7u)   /* v2.7: loop depth      */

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
static inline uint32_t mm_clk_mhz(void)                { uint32_t m = mm_rd(MM_HWCFG) >> 16; return m ? m : 100; }

/* ---------------------------------------------------------------- AXI DMA, simple mode */
#define DMA_MM2S_CR        0x00u
#define DMA_MM2S_SR        0x04u
#define DMA_MM2S_SA        0x18u
#define DMA_MM2S_LEN       0x28u   /* writing the length starts the transfer */
#define DMA_S2MM_CR        0x30u
#define DMA_S2MM_SR        0x34u
#define DMA_S2MM_DA        0x48u
#define DMA_S2MM_LEN       0x58u
#define DMA_CR_RUN         (1u << 0)
#define DMA_CR_RESET       (1u << 2)
#define DMA_CR_IOC_EN      (1u << 12)
#define DMA_SR_HALTED      (1u << 0)
#define DMA_SR_ERR_MASK    0x0770u  /* internal / slave / decode / SG errors */
#define DMA_SR_IOC         (1u << 12)

/* reset a DMA and start both its channels (call once at program start) */
static inline int mm_dma_init(uint32_t base, int has_s2mm)
{
    int t = 1000000;
    Xil_Out32(base + DMA_MM2S_CR, DMA_CR_RESET);
    while ((Xil_In32(base + DMA_MM2S_CR) & DMA_CR_RESET) && --t) ;
    if (!t) return -1;
    Xil_Out32(base + DMA_MM2S_CR, DMA_CR_RUN | DMA_CR_IOC_EN);
    if (has_s2mm) Xil_Out32(base + DMA_S2MM_CR, DMA_CR_RUN | DMA_CR_IOC_EN);
    return (Xil_In32(base + DMA_MM2S_SR) & DMA_SR_HALTED) ? -2 : 0;
}

/* start DDR -> stream (buffer 16-byte aligned, length a multiple of 16) */
static inline void mm_dma_mm2s_start(uint32_t base, const void *buf, uint32_t bytes)
{
    Xil_Out32(base + DMA_MM2S_SR, DMA_SR_IOC);                 /* clear old "done" */
    Xil_Out32(base + DMA_MM2S_SA, (uint32_t)(UINTPTR)buf);
    Xil_Out32(base + DMA_MM2S_LEN, bytes);
}

/* start stream -> DDR */
static inline void mm_dma_s2mm_start(uint32_t base, void *buf, uint32_t bytes)
{
    Xil_Out32(base + DMA_S2MM_SR, DMA_SR_IOC);
    Xil_Out32(base + DMA_S2MM_DA, (uint32_t)(UINTPTR)buf);
    Xil_Out32(base + DMA_S2MM_LEN, bytes);
}

/* wait for a channel: 0 = done, -1 = DMA error, -2 = timeout */
static inline int mm_dma_wait(uint32_t base, uint32_t sr_off)
{
    int t = 10000000;
    uint32_t sr;
    do { sr = Xil_In32(base + sr_off); } while (!(sr & (DMA_SR_IOC | DMA_SR_ERR_MASK)) && --t);
    if (sr & DMA_SR_ERR_MASK) return -1;
    return t ? 0 : -2;
}
#define mm_dma_mm2s_wait(base)  mm_dma_wait((base), DMA_MM2S_SR)
#define mm_dma_s2mm_wait(base)  mm_dma_wait((base), DMA_S2MM_SR)

#endif
