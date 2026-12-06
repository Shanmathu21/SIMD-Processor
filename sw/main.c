/* ==========================================================================
 * main.c - v2 performance test of the matrix-multiply accelerator
 *
 * Use in Vitis: empty application, add THIS file and mm_accel.h to src/
 * (not test_8x8.c or lms_test.c - one main() only). UART 115200 baud.
 * For fair ARM timings build with -O2 (Release, or C/C++ Build Settings ->
 * Optimization -O2); the Debug default -O0 makes the ARM about 7x slower.
 *
 * PART 1  one M1 x N1 x K1 multiply (64x64x64 by default), time of each step:
 *         load A then B (one after the other)  vs  A and B at the same time
 *         (DMA 0 on HP0 + DMA 1 on HP2), compute, unload C.
 * PART 2  8 multiplies of 32x32x64 in a row:
 *         without overlap  vs  BRAM ping/pong (next A/B load and previous C
 *         unload run while the array computes).
 * Every result is checked against the ARM.
 * ========================================================================== */
#include <stdio.h>
#include <stdint.h>
#include "xil_cache.h"
#include "xtime_l.h"
#include "mm_accel.h"

/* ------------------------------------------------------------ part 1 sizes */
#define M1 64
#define N1 64
#define K1 64
/* ------------------------------------------------------------ part 2 sizes (fit in half a BRAM) */
#define M2 32
#define N2 32
#define K2 64
#define JOBS 8
#define HALF 256                       /* BRAM rows per ping/pong half */

static int16_t A1[M1 * K1] __attribute__((aligned(64)));
static int16_t B1[K1 * N1] __attribute__((aligned(64)));
static int16_t C1[M1 * N1] __attribute__((aligned(64)));
static int16_t R1[M1 * N1];
static int16_t A2[2][M2 * K2] __attribute__((aligned(64)));
static int16_t B2[2][K2 * N2] __attribute__((aligned(64)));
static int16_t C2[JOBS][M2 * N2] __attribute__((aligned(64)));
static int16_t R2[2][M2 * N2];

static double us(XTime t) { return 1e6 * (double)t / COUNTS_PER_SECOND; }

static int16_t sat16(int64_t x) { return x > 32767 ? 32767 : (x < -32768 ? -32768 : (int16_t)x); }

static void matmul_arm(const int16_t *A, const int16_t *B, int16_t *C, int M, int N, int K)
{
    for (int i = 0; i < M; i++)
        for (int j = 0; j < N; j++) {
            int64_t acc = 0;
            for (int k = 0; k < K; k++) acc += (int32_t)A[i * K + k] * B[k * N + j];
            C[i * N + j] = sat16((acc + 16384) >> 15);
        }
}

static int compare(const int16_t *x, const int16_t *y, int n)
{
    int bad = 0;
    for (int i = 0; i < n; i++) if (x[i] != y[i]) bad++;
    return bad;
}

static void fail(const char *what)
{
    printf("ERROR: %s  (STATUS 0x%02lx, DMA0 SR 0x%08lx / 0x%08lx, DMA1 SR 0x%08lx)\r\n", what,
           (unsigned long)mm_rd(MM_STATUS),
           (unsigned long)Xil_In32(MM_DMA_A_BASE + DMA_MM2S_SR),
           (unsigned long)Xil_In32(MM_DMA_A_BASE + DMA_S2MM_SR),
           (unsigned long)Xil_In32(MM_DMA_B_BASE + DMA_MM2S_SR));
    while (1) ;
}

/* start loading A (DMA 0) and B (DMA 1) into BRAM rows abase / bbase */
static void load_start(const int16_t *A, int bytesA, int abase, const int16_t *B, int bytesB, int bbase)
{
    mm_wr(MM_LOAD_A_ADDR, abase);
    mm_wr(MM_LOAD_B_ADDR, bbase);
    mm_dma_mm2s_start(MM_DMA_A_BASE, A, bytesA);
    mm_dma_mm2s_start(MM_DMA_B_BASE, B, bytesB);
}
static void load_wait(void)
{
    if (mm_dma_mm2s_wait(MM_DMA_A_BASE)) fail("DMA 0 (A) load");
    if (mm_dma_mm2s_wait(MM_DMA_B_BASE)) fail("DMA 1 (B) load");
}

static void mmul_start(int M, int N, int K, int ab, int bb, int cb)
{
    mm_wr(MM_DIM_M, M);   mm_wr(MM_DIM_N, N);   mm_wr(MM_DIM_K, K);
    mm_wr(MM_A_BASE, ab); mm_wr(MM_B_BASE, bb); mm_wr(MM_C_BASE, cb);
    mm_wr(MM_OPTIONS, MM_OPT_Q15);
    mm_wr(MM_CTRL, 1);
}
static void mmul_wait(void)
{
    uint32_t st;
    int t = 10000000;
    do { st = mm_rd(MM_STATUS); } while (!(st & MM_ST_DONE) && --t);
    if (!t) fail("accelerator timeout");
    if (st & MM_ST_ERR) fail("accelerator refused the sizes");
}

static void unload_start(int16_t *C, int rows, int cb)
{
    mm_dma_s2mm_start(MM_DMA_A_BASE, C, rows * 16);   /* arm the DMA first */
    mm_wr(MM_UNLOAD_ADDR, cb);
    mm_wr(MM_UNLOAD_ROWS, rows);
}
static void unload_wait(void)
{
    if (mm_dma_s2mm_wait(MM_DMA_A_BASE)) fail("DMA 0 (C) unload");
}

int main(void)
{
    XTime t0, t1, t2, t3, ta, tb;
    uint32_t cyc, mhz;
    int bad;

    printf("\r\n===== matrix-multiply accelerator v2: performance test =====\r\n");
    if (mm_rd(MM_INFO) != 0x4D080200u) { printf("ERROR: INFO 0x%08lx - FPGA not programmed?\r\n", (unsigned long)mm_rd(MM_INFO)); return 1; }
    mhz = mm_clk_mhz();
    printf("hardware version %lu, PL clock %lu MHz\r\n", (unsigned long)((mm_rd(MM_HWCFG) >> 8) & 0xFF), (unsigned long)mhz);
    if (mm_dma_init(MM_DMA_A_BASE, 1) || mm_dma_init(MM_DMA_B_BASE, 0)) { printf("ERROR: DMA init\r\n"); return 1; }

    /* ---------------- data */
    for (int i = 0; i < M1 * K1; i++) A1[i] = (int16_t)((i * 37 % 6001) - 3000);
    for (int i = 0; i < K1 * N1; i++) B1[i] = (int16_t)((i * 53 % 6001) - 3000);
    for (int p = 0; p < 2; p++) {
        for (int i = 0; i < M2 * K2; i++) A2[p][i] = (int16_t)(((i + 101 * p) * 41 % 7001) - 3500);
        for (int i = 0; i < K2 * N2; i++) B2[p][i] = (int16_t)(((i + 77 * p) * 29 % 7001) - 3500);
    }
    Xil_DCacheFlushRange((UINTPTR)A1, sizeof(A1));  Xil_DCacheFlushRange((UINTPTR)B1, sizeof(B1));
    Xil_DCacheFlushRange((UINTPTR)A2, sizeof(A2));  Xil_DCacheFlushRange((UINTPTR)B2, sizeof(B2));
    Xil_DCacheFlushRange((UINTPTR)C1, sizeof(C1));  Xil_DCacheFlushRange((UINTPTR)C2, sizeof(C2));

    /* ---------------- ARM reference (also timed) */
    XTime_GetTime(&t0);
    matmul_arm(A1, B1, R1, M1, N1, K1);
    XTime_GetTime(&t1);
    for (int p = 0; p < 2; p++) matmul_arm(A2[p], B2[p], R2[p], M2, N2, K2);
    printf("ARM only, %dx%dx%-10d: %9.2f us\r\n", M1, N1, K1, us(t1 - t0));

    /* ================= PART 1: one M1 x N1 x K1 multiply, step by step ================= */
    printf("\r\nPART 1: %dx%dx%d, time of each step\r\n", M1, N1, K1);
    /* (a) A then B, one DMA at a time - like v1 */
    XTime_GetTime(&t0);
    mm_wr(MM_LOAD_A_ADDR, 0);
    mm_dma_mm2s_start(MM_DMA_A_BASE, A1, sizeof(A1));
    if (mm_dma_mm2s_wait(MM_DMA_A_BASE)) fail("load A");
    mm_wr(MM_LOAD_B_ADDR, 0);
    mm_dma_mm2s_start(MM_DMA_B_BASE, B1, sizeof(B1));
    if (mm_dma_mm2s_wait(MM_DMA_B_BASE)) fail("load B");
    XTime_GetTime(&t1);
    ta = t1 - t0;
    /* (b) A and B at the same time - v2 */
    XTime_GetTime(&t0);
    load_start(A1, sizeof(A1), 0, B1, sizeof(B1), 0);
    load_wait();
    XTime_GetTime(&t1);
    tb = t1 - t0;
    if (mm_rd(MM_LOAD_A_COUNT) != M1 * K1 / 8 || mm_rd(MM_LOAD_B_COUNT) != K1 * N1 / 8) fail("row counts");
    /* compute */
    mmul_start(M1, N1, K1, 0, 0, 0);
    mmul_wait();
    XTime_GetTime(&t2);
    cyc = mm_rd(MM_CYCLES);
    /* unload */
    unload_start(C1, M1 * N1 / 8, 0);
    unload_wait();
    XTime_GetTime(&t3);
    Xil_DCacheInvalidateRange((UINTPTR)C1, sizeof(C1));
    bad = compare(C1, R1, M1 * N1);

    printf("  load A then B (1 DMA)   : %9.2f us\r\n", us(ta));
    printf("  load A + B together     : %9.2f us   (2 DMAs, HP0 + HP2)\r\n", us(tb));
    printf("  compute                 : %9.2f us   (%lu cycles at %lu MHz, %.1f%% PE use)\r\n",
           us(t2 - t1), (unsigned long)cyc, (unsigned long)mhz, 100.0 * M1 * N1 * K1 / (64.0 * cyc));
    printf("  unload C                : %9.2f us\r\n", us(t3 - t2));
    printf("  total (parallel load)   : %9.2f us   -> %s, %d of %d values wrong\r\n",
           us(t3 - t0), bad ? "FAIL" : "PASS", bad, M1 * N1);

    /* ================= PART 2: 8 jobs of 32x32x64 ================= */
    printf("\r\nPART 2: %d multiplies of %dx%dx%d in a row\r\n", JOBS, M2, N2, K2);
    {
        const int bytesA = M2 * K2 * 2, bytesB = K2 * N2 * 2, rowsC = M2 * N2 / 8;
        int bad2 = 0;

        /* (a) one job after the other, nothing overlapped */
        XTime_GetTime(&t0);
        for (int j = 0; j < JOBS; j++) {
            load_start(A2[j & 1], bytesA, 0, B2[j & 1], bytesB, 0);
            load_wait();
            mmul_start(M2, N2, K2, 0, 0, 0);
            mmul_wait();
            unload_start(C2[j], rowsC, 0);
            unload_wait();
        }
        XTime_GetTime(&t1);
        for (int j = 0; j < JOBS; j++) {
            Xil_DCacheInvalidateRange((UINTPTR)C2[j], sizeof(C2[j]));
            bad2 += compare(C2[j], R2[j & 1], M2 * N2);
        }
        printf("  without overlap         : %9.2f us  (%7.2f us per job)  %s\r\n",
               us(t1 - t0), us(t1 - t0) / JOBS, bad2 ? "FAIL" : "PASS");

        /* (b) ping/pong: job j computes in half h while job j+1 loads into
               the other half and C of job j-1 streams out */
        for (int j = 0; j < JOBS; j++) {
            for (int i = 0; i < M2 * N2; i++) C2[j][i] = 0x7777;
            Xil_DCacheFlushRange((UINTPTR)C2[j], sizeof(C2[j]));
        }
        bad2 = 0;
        XTime_GetTime(&t0);
        load_start(A2[0], bytesA, 0, B2[0], bytesB, 0);
        load_wait();
        for (int j = 0; j < JOBS; j++) {
            int h = (j & 1) * HALF;                       /* this job's half   */
            mmul_start(M2, N2, K2, h, h, h);
            if (j + 1 < JOBS)                             /* next job -> other half */
                load_start(A2[(j + 1) & 1], bytesA, HALF - h, B2[(j + 1) & 1], bytesB, HALF - h);
            if (j > 0)                                    /* previous C out */
                unload_start(C2[j - 1], rowsC, HALF - h);
            mmul_wait();
            if (j + 1 < JOBS) load_wait();
            if (j > 0) unload_wait();
        }
        unload_start(C2[JOBS - 1], rowsC, ((JOBS - 1) & 1) * HALF);
        unload_wait();
        XTime_GetTime(&t1);
        for (int j = 0; j < JOBS; j++) {
            Xil_DCacheInvalidateRange((UINTPTR)C2[j], sizeof(C2[j]));
            bad2 += compare(C2[j], R2[j & 1], M2 * N2);
        }
        printf("  with ping/pong overlap  : %9.2f us  (%7.2f us per job)  %s\r\n",
               us(t1 - t0), us(t1 - t0) / JOBS, bad2 ? "FAIL" : "PASS");
        printf("  compute only, per job   : %9.2f us  (%lu cycles)\r\n",
               (double)mm_rd(MM_CYCLES) / mhz, (unsigned long)mm_rd(MM_CYCLES));
    }
    printf("\r\n===== done =====\r\n");
    return 0;
}
