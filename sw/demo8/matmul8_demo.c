/* ==========================================================================
 * matmul8_demo.c - ONE 8x8 matrix multiply C = A * B on the accelerator,
 *                  with all the data written right here in the code.
 *
 * Vitis: app "mm_demo8", src/ = this file + mm_accel.h. UART 115200.
 * To try other numbers: change A and B below, Ctrl+S, build, Run.
 *
 * Prints A, B, the hardware result, the ARM result, PASS/FAIL, the clock
 * cycles (35 = 8 issue clocks + 27 pipeline clocks) and one entry worked out
 * by hand, so the answer can be checked on paper.
 * ========================================================================== */
#include <stdio.h>
#include <stdint.h>
#include "xil_cache.h"
#include "xtime_l.h"
#include "mm_accel.h"

/* ------------------------------------------------------------ EDIT HERE */
/* 0 = integer mode: C = A*B exactly (saturated to -32768..32767)
 * 1 = Q15 mode    : numbers are fractions x/32768, C = round(A*B / 32768) */
#define USE_Q15 0

static const int16_t A_init[8][8] = {
    {  1,  2,  3,  4,  5,  6,  7,  8 },
    {  2,  0,  1,  0,  2,  0,  1,  0 },
    { -1,  1, -1,  1, -1,  1, -1,  1 },
    {  3,  3,  3,  3,  0,  0,  0,  0 },
    {  1,  0,  0,  0,  0,  0,  0,  1 },
    {  5, -2,  4, -3,  2, -1,  0,  6 },
    {  0,  1,  2,  3,  4,  5,  6,  7 },
    {  9,  8,  7,  6,  5,  4,  3,  2 },
};

static const int16_t B_init[8][8] = {
    {  1,  0,  0,  0,  0,  0,  0,  2 },
    {  0,  1,  0,  0,  0,  0,  3,  0 },
    {  0,  0,  1,  0,  0, -1,  0,  0 },
    {  0,  0,  0,  1,  4,  0,  0,  0 },
    {  2,  2,  2,  2,  2,  2,  2,  2 },
    {  1, -1,  1, -1,  1, -1,  1, -1 },
    {  0,  0,  0,  0,  0,  0,  0,  5 },
    {  3,  1,  4,  1,  5,  9,  2,  6 },
};
/* ----------------------------------------------------------------------- */

#define BYTES (8 * 8 * 2)                 /* 128 bytes = 8 BRAM rows of 8 values */
static int16_t A[64] __attribute__((aligned(64)));
static int16_t B[64] __attribute__((aligned(64)));
static int16_t C[64] __attribute__((aligned(64)));
static int16_t R[64];                     /* ARM reference */

static int16_t sat16(int64_t v) { return v > 32767 ? 32767 : (v < -32768 ? -32768 : (int16_t)v); }

static void show(const char *name, const int16_t *m)
{
    printf("\r\n%s\r\n", name);
    for (int i = 0; i < 8; i++) {
        printf("   ");
        for (int j = 0; j < 8; j++) printf("%7d", m[i * 8 + j]);
        printf("\r\n");
    }
}

static int fail(const char *what)
{
    printf("\r\nERROR: %s (STATUS 0x%02lx)\r\n===== done =====\r\n", what, (unsigned long)mm_rd(MM_STATUS));
    return 1;
}

/* DDR buffer -> Matrix A BRAM (dest 0, DMA 0) or Matrix B BRAM (dest 1, DMA 1), from row 0 */
static int load(const int16_t *buf, int dest)
{
    uint32_t dma = dest ? MM_DMA_B_BASE : MM_DMA_A_BASE;
    Xil_DCacheFlushRange((UINTPTR)buf, BYTES);
    mm_wr(dest ? MM_LOAD_B_ADDR : MM_LOAD_A_ADDR, 0);
    mm_dma_mm2s_start(dma, buf, BYTES);
    if (mm_dma_mm2s_wait(dma)) return -1;
    return mm_rd(dest ? MM_LOAD_B_COUNT : MM_LOAD_A_COUNT) == 8 ? 0 : -1;
}

int main(void)
{
    XTime t0, t1, t2;
    uint32_t st, cyc;
    int bad = 0, t = 10000000;

    printf("\r\n===== 8x8 matrix multiply on the accelerator (%s mode) =====\r\n",
           USE_Q15 ? "Q15" : "integer");
    if (mm_rd(MM_INFO) != 0x4D080200u) return fail("INFO register wrong - FPGA not programmed?");
    if (mm_dma_init(MM_DMA_A_BASE, 1) || mm_dma_init(MM_DMA_B_BASE, 0)) return fail("DMA init");

    for (int i = 0; i < 64; i++) { A[i] = A_init[i / 8][i % 8]; B[i] = B_init[i / 8][i % 8]; C[i] = 0x7777; }
    show("A", A);
    show("B", B);

    /* ---------------- hardware: load, compute, unload */
    XTime_GetTime(&t0);
    if (load(A, 0) || load(B, 1)) return fail("loading A / B");
    mm_wr(MM_DIM_M, 8);  mm_wr(MM_DIM_N, 8);  mm_wr(MM_DIM_K, 8);
    mm_wr(MM_A_BASE, 0); mm_wr(MM_B_BASE, 0); mm_wr(MM_C_BASE, 0);
    mm_wr(MM_OPTIONS, USE_Q15 ? MM_OPT_Q15 : 0);
    mm_wr(MM_CTRL, 1);                                        /* START */
    do { st = mm_rd(MM_STATUS); } while (!(st & MM_ST_DONE) && --t);
    if (!t || (st & MM_ST_ERR)) return fail("multiply");
    cyc = mm_rd(MM_CYCLES);
    Xil_DCacheFlushRange((UINTPTR)C, BYTES);
    mm_dma_s2mm_start(MM_DMA_A_BASE, C, BYTES);
    mm_wr(MM_UNLOAD_ADDR, 0);
    mm_wr(MM_UNLOAD_ROWS, 8);                                 /* C BRAM -> DDR */
    if (mm_dma_s2mm_wait(MM_DMA_A_BASE)) return fail("unloading C");
    Xil_DCacheInvalidateRange((UINTPTR)C, BYTES);
    XTime_GetTime(&t1);

    /* ---------------- ARM: the same maths */
    for (int i = 0; i < 8; i++)
        for (int j = 0; j < 8; j++) {
            int64_t acc = 0;
            for (int k = 0; k < 8; k++) acc += (int32_t)A[i * 8 + k] * B[k * 8 + j];
            R[i * 8 + j] = sat16(USE_Q15 ? (acc + 16384) >> 15 : acc);
        }
    XTime_GetTime(&t2);

    show("C from the HARDWARE", C);
    show("C from the ARM (expected)", R);

    for (int i = 0; i < 64; i++)
        if (C[i] != R[i]) {
            if (bad < 8) printf("   MISMATCH C[%d][%d]: hw %d, ARM %d\r\n", i / 8, i % 8, C[i], R[i]);
            bad++;
        }

    /* one entry by hand: C[0][0] = row 0 of A . column 0 of B */
    printf("\r\ncheck by hand: C[0][0] = ");
    for (int k = 0; k < 8; k++) printf("%s(%d)(%d)", k ? " + " : "", A[k], B[k * 8]);
    printf(" = %d\r\n", R[0]);

    printf("\r\nresult     : %s (%d of 64 values wrong)\r\n", bad ? "FAIL" : "PASS", bad);
    printf("saturation : %s\r\n", (st & MM_ST_SAT) ? "yes (a value did not fit in 16 bits)" : "no");
    printf("compute    : %lu clock cycles = %lu ns at %lu MHz (8 issue + 27 pipeline)\r\n",
           (unsigned long)cyc, (unsigned long)(cyc * 1000 / mm_clk_mhz()), (unsigned long)mm_clk_mhz());
    printf("hardware incl. DMA load/unload: %.2f us,  ARM alone: %.2f us\r\n",
           1e6 * (double)(t1 - t0) / COUNTS_PER_SECOND, 1e6 * (double)(t2 - t1) / COUNTS_PER_SECOND);
    printf("===== done =====\r\n");
    return 0;
}
