/* ==========================================================================
 * lms_test.c - Block-LMS adaptive filter running on the matrix accelerator
 *
 * Vitis: put THIS file, ../mm_accel.h and lms_data.h (made by
 * gen_lms_data.py) in the application's src/. Do not add test_8x8.c or
 * main.c to the same application (one main() only). UART 115200 baud.
 *
 * ALL arithmetic of the LMS update runs in the accelerator. Each step is
 * written as a matrix multiply (Q15, round, saturate in write_back):
 *
 *   P = taps, L = block length, X = P x L tap-delay matrix (X[k][j] = x[n_j-k])
 *
 *   step 1   r = X^T w - d      MMUL, TA flag.  A^T = Xaug = [ X ; d^T ; 0 ]
 *                               B = [ w ; -1 ]   (-1.0 = -32768 is exact in Q15)
 *   step 2   g = X r            MMUL, same X already in Matrix A BRAM
 *   step 3   w = w - mu * g     MMUL  [ I/2  I/2  -mu*I ] * [ w ; w ; g ]
 *                               (two halves give an exact 1.0)
 *
 *   r = y - d = -e, so step 3 is the usual  w <- w + mu * X * e.
 *   Blocks longer than one hardware call (L > LMS_SUB) are split into
 *   sub-blocks; their g's are summed inside step 3 (more -mu*I columns).
 *
 * Vectors are stored as P x 8 / L x 8 matrices (value in column 0, other
 * columns 0), which is exactly the layout the accelerator writes back, so
 * results go  Matrix C BRAM -> DMA -> DDR -> DMA -> Matrix B BRAM  without
 * the ARM touching them.
 *
 * ARM work per block: copy samples into Xaug (data layout only), start DMAs,
 * write registers. The ARM ALSO runs the same integer maths separately as a
 * bit-exact reference, only to check the hardware and to compare speed.
 * ========================================================================== */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "xparameters.h"
#include "xaxidma.h"
#include "xil_cache.h"
#include "xtime_l.h"

#if defined(XPAR_CTRL_REGS_BASEADDR)
  #define MM_BASE XPAR_CTRL_REGS_BASEADDR
#else
  #define MM_BASE 0x43C00000u
#endif
#include "mm_accel.h"
#include "lms_data.h"

/* ------------------------------------------------------------ sizes */
#define P      LMS_P                 /* taps                               */
#define L      LMS_L                 /* block length                       */
#define LS     LMS_SUB               /* samples per hardware sub-block     */
#define S      (L / LS)              /* sub-blocks per block               */
#define NB     LMS_BLOCKS
#define MUQ    LMS_MU_Q15
#define KX     (P + 8)               /* rows of Xaug = K of step 1         */
#define K3     ((2 + S) * P)         /* K of step 3                        */
#define ROWS(n_values) ((n_values) / 8)

/* ------------------------------------------------------------ BRAM map (rows of 8 x int16) */
#define XA_BASE   0                                   /* Matrix A: Xaug             */
#define A3_BASE   (MM_BRAM_ROWS - ROWS(P * K3))       /* Matrix A: step-3 constants */
#define W1_BASE   0                                   /* Matrix B: w   (step 1)     */
#define K1_BASE   (P)                                 /* Matrix B: [-1 ; 0] block   */
#define R_BASE    (P + 8)                             /* Matrix B: r   (step 2)     */
#define U_BASE    (R_BASE + LS)                       /* Matrix B: [w;w;g..] step 3 */
#define C1_BASE   0                                   /* Matrix C: r                */
#define C2_BASE   256                                 /* Matrix C: g                */
#define C3_BASE   384                                 /* Matrix C: new w            */

#if (P % 8) || (L % 8) || (LS % 8) || (L % LS)
#error "LMS_P, LMS_L, LMS_SUB must be multiples of 8 and LMS_SUB must divide LMS_L"
#endif
#if (LS > 248) || (KX > 248) || (K3 > 248)
#error "a matrix dimension exceeds 248 - use a smaller LMS_SUB or fewer taps"
#endif
#if (ROWS(KX * LS) > A3_BASE) || (U_BASE + K3 > MM_BRAM_ROWS) || (LS > C2_BASE) || (P > 128)
#error "LMS sizes do not fit in the BRAMs - regenerate lms_data.h with gen_lms_data.py"
#endif

#define TIMEOUT 10000000

/* ------------------------------------------------------------ DDR buffers (DMA, 64-B aligned) */
static int16_t xaug_buf[KX * LS]  __attribute__((aligned(64)));
static int16_t a3_buf[P * K3]     __attribute__((aligned(64)));
static int16_t k1_buf[8 * 8]      __attribute__((aligned(64)));
static int16_t w_buf[P * 8]       __attribute__((aligned(64)));
static int16_t r_buf[LS * 8]      __attribute__((aligned(64)));
static int16_t g_buf[P * 8]       __attribute__((aligned(64)));

/* ------------------------------------------------------------ reference (ARM, same integer maths) */
static int16_t ref_w[P], ref_r[LS], ref_g[P];

static XAxiDma dma;
static uint32_t hw_cycles, sat_steps, n_mmul;

/* ============================================================ helpers */
static inline int16_t q15_round(int64_t acc)          /* = write_back in Q15 mode */
{
    acc = (acc + 16384) >> 15;
    return acc > 32767 ? 32767 : (acc < -32768 ? -32768 : (int16_t)acc);
}

static void fail(const char *what)
{
    uint32_t st = mm_rd(MM_STATUS);
    printf("\r\nERROR: %s\r\n", what);
    printf("  STATUS=0x%02lx LOAD_COUNT=%lu CYCLES=%lu  DMA MM2S SR=0x%08lx S2MM SR=0x%08lx\r\n",
           (unsigned long)st, (unsigned long)mm_rd(MM_LOAD_COUNT), (unsigned long)mm_rd(MM_CYCLES),
           (unsigned long)XAxiDma_ReadReg(dma.RegBase, XAXIDMA_TX_OFFSET + XAXIDMA_SR_OFFSET),
           (unsigned long)XAxiDma_ReadReg(dma.RegBase, XAXIDMA_RX_OFFSET + XAXIDMA_SR_OFFSET));
    while (1) ;
}

/* DDR -> Matrix A (dest 0) or Matrix B (dest 1) BRAM, starting at BRAM row 'row' */
static void dma_load(const int16_t *buf, int rows, int dest, int row)
{
    int t = TIMEOUT;
    Xil_DCacheFlushRange((UINTPTR)buf, rows * 16);
    mm_wr(MM_LOAD_DEST, dest);
    mm_wr(MM_LOAD_ADDR, row);
    if (XAxiDma_SimpleTransfer(&dma, (UINTPTR)buf, rows * 16, XAXIDMA_DMA_TO_DEVICE) != XST_SUCCESS)
        fail("DMA MM2S start");
    while (XAxiDma_Busy(&dma, XAXIDMA_DMA_TO_DEVICE) && --t) ;
    if (!t || (int)mm_rd(MM_LOAD_COUNT) != rows) fail("DMA MM2S (DDR -> BRAM)");
}

/* Matrix C BRAM rows [row, row+rows) -> DDR */
static void dma_unload(int16_t *buf, int rows, int row)
{
    int t = TIMEOUT;
    Xil_DCacheFlushRange((UINTPTR)buf, rows * 16);
    if (XAxiDma_SimpleTransfer(&dma, (UINTPTR)buf, rows * 16, XAXIDMA_DEVICE_TO_DMA) != XST_SUCCESS)
        fail("DMA S2MM start");
    mm_wr(MM_UNLOAD_ADDR, row);
    mm_wr(MM_UNLOAD_ROWS, rows);
    while (XAxiDma_Busy(&dma, XAXIDMA_DEVICE_TO_DMA) && --t) ;
    if (!t) fail("DMA S2MM (BRAM -> DDR)");
    Xil_DCacheInvalidateRange((UINTPTR)buf, rows * 16);
}

/* one accelerator multiply: C(m x n) = A(m x k) * B(k x n), Q15 */
static void mmul(int m, int n, int k, int a_row, int b_row, int c_row, uint32_t opt)
{
    uint32_t st;
    int t = TIMEOUT;
    mm_wr(MM_DIM_M, m);   mm_wr(MM_DIM_N, n);   mm_wr(MM_DIM_K, k);
    mm_wr(MM_A_BASE, a_row);  mm_wr(MM_B_BASE, b_row);  mm_wr(MM_C_BASE, c_row);
    mm_wr(MM_OPTIONS, opt);
    mm_wr(MM_CTRL, 1);
    do { st = mm_rd(MM_STATUS); } while (!(st & MM_ST_DONE) && --t);
    if (!t) fail("accelerator timeout");
    if (st & MM_ST_ERR) fail("accelerator refused the sizes");
    if (st & MM_ST_SAT) sat_steps++;
    hw_cycles += mm_rd(MM_CYCLES);
    n_mmul++;
}

/* Xaug (KX x LS, row-major) for block b, sub-block s:
 * rows 0..P-1 = X (X[k][j] = x[n0+j-k]), row P = d, rows P+1..P+7 = 0 */
static void build_xaug(int b, int s)
{
    int n0 = P - 1 + b * L + s * LS;
    for (int k = 0; k < P; k++)
        memcpy(&xaug_buf[k * LS], &lms_x[n0 - k], LS * sizeof(int16_t));
    memcpy(&xaug_buf[P * LS], &lms_d[n0], LS * sizeof(int16_t));
    memset(&xaug_buf[(P + 1) * LS], 0, 7 * LS * sizeof(int16_t));
}

/* ============================================================ the LMS block on the accelerator */
static double hw_block(int b)
{
    double err = 0.0;
    /* w goes to Matrix B three times: for step 1, and twice for step 3 */
    dma_load(w_buf, P, 1, W1_BASE);
    dma_load(w_buf, P, 1, U_BASE);
    dma_load(w_buf, P, 1, U_BASE + P);

    for (int s = 0; s < S; s++) {
        build_xaug(b, s);
        dma_load(xaug_buf, ROWS(KX * LS), 0, XA_BASE);

        /* step 1: r = Xaug^T [w ; -1] = y - d                (LS x 8)  */
        mmul(LS, 8, KX, XA_BASE, W1_BASE, C1_BASE, MM_OPT_Q15 | MM_OPT_TA);
        dma_unload(r_buf, LS, C1_BASE);
        dma_load(r_buf, LS, 1, R_BASE);

        /* step 2: g = X r                                      (P x 8)  */
        mmul(P, 8, LS, XA_BASE, R_BASE, C2_BASE, MM_OPT_Q15);
        dma_unload(g_buf, P, C2_BASE);
        dma_load(g_buf, P, 1, U_BASE + (2 + s) * P);

        for (int j = 0; j < LS; j++) {             /* monitoring only: error power */
            double e = r_buf[j * 8] / 32768.0;
            err += e * e;
        }
    }
    /* step 3: w = [I/2 I/2 -mu*I ...] [w ; w ; g ...]           (P x 8)  */
    mmul(P, 8, K3, A3_BASE, U_BASE, C3_BASE, MM_OPT_Q15);
    dma_unload(w_buf, P, C3_BASE);
    return err / L;
}

/* ============================================================ same block on the ARM (reference) */
static void ref_block(int b, int64_t *g_sum)
{
    for (int i = 0; i < P; i++) g_sum[i] = 0;
    for (int s = 0; s < S; s++) {
        int n0 = P - 1 + b * L + s * LS;
        for (int j = 0; j < LS; j++) {                         /* step 1 */
            int64_t acc = -32768LL * lms_d[n0 + j];
            for (int k = 0; k < P; k++) acc += (int32_t)lms_x[n0 + j - k] * ref_w[k];
            ref_r[j] = q15_round(acc);
        }
        for (int k = 0; k < P; k++) {                          /* step 2 */
            int64_t acc = 0;
            for (int j = 0; j < LS; j++) acc += (int32_t)lms_x[n0 + j - k] * ref_r[j];
            ref_g[k] = q15_round(acc);
            g_sum[k] += ref_g[k];
        }
    }
    for (int k = 0; k < P; k++)                                /* step 3 */
        ref_w[k] = q15_round(32768LL * ref_w[k] - (int64_t)MUQ * g_sum[k]);
}

/* ============================================================ setup */
static void init_constants(void)
{
    /* K1: row 0 = [-1.0, 0 ...] -> adds -d in step 1 */
    memset(k1_buf, 0, sizeof(k1_buf));
    k1_buf[0] = -32768;
    /* A3 (P x K3): [ 0.5*I | 0.5*I | -mu*I | -mu*I ... ] */
    memset(a3_buf, 0, sizeof(a3_buf));
    for (int i = 0; i < P; i++) {
        a3_buf[i * K3 + i]     = 16384;
        a3_buf[i * K3 + P + i] = 16384;
        for (int s = 0; s < S; s++) a3_buf[i * K3 + (2 + s) * P + i] = (int16_t)(-MUQ);
    }
    memset(w_buf, 0, sizeof(w_buf));                 /* w starts at 0 */
    memset(ref_w, 0, sizeof(ref_w));
    dma_load(a3_buf, ROWS(P * K3), 0, A3_BASE);      /* stays in Matrix A BRAM */
    dma_load(k1_buf, 8, 1, K1_BASE);                 /* stays in Matrix B BRAM */
}

/* 10*log10(v) without libm (Vitis standalone does not link -lm by default) */
static double db(double v)
{
    int e2 = 0;
    double z, z2, ln_m;
    if (v <= 1e-20) return -200.0;
    while (v >= 2.0) { v *= 0.5; e2++; }
    while (v < 1.0)  { v *= 2.0; e2--; }
    z = (v - 1.0) / (v + 1.0);  z2 = z * z;           /* ln(v) = 2 atanh(z), v in [1,2) */
    ln_m = 2.0 * z * (1.0 + z2 / 3 + z2 * z2 / 5 + z2 * z2 * z2 / 7 + z2 * z2 * z2 * z2 / 9);
    return 10.0 * (ln_m + e2 * 0.69314718055994531) / 2.30258509299404568;
}

int main(void)
{
    XAxiDma_Config *cfg;
    XTime t0, t1, hw_t = 0, arm_t = 0;
    static int64_t g_sum[P];
    int bad_blocks = 0;

    printf("\r\n===== Block-LMS on the matrix accelerator =====\r\n");
    printf("taps P=%d, block L=%d (%d hardware sub-block(s) of %d), %d blocks, mu=%.6f\r\n",
           P, L, S, LS, NB, MUQ / 32768.0);
    printf("per block: %d accelerator multiplies, %d DMA transfers\r\n", 2 * S + 1, 3 + 5 * S + 1);
    if (mm_rd(MM_INFO) != 0x4D080200u) {
        printf("ERROR: INFO register 0x%08lx - FPGA not programmed / wrong base address\r\n",
               (unsigned long)mm_rd(MM_INFO));
        return 1;
    }
#ifdef XPAR_AXIDMA_0_DEVICE_ID
    cfg = XAxiDma_LookupConfig(XPAR_AXIDMA_0_DEVICE_ID);
#else
    cfg = XAxiDma_LookupConfig(XPAR_AXI_DMA_0_BASEADDR);
#endif
    if (!cfg || XAxiDma_CfgInitialize(&dma, cfg) != XST_SUCCESS) { printf("ERROR: DMA init\r\n"); return 1; }
    XAxiDma_IntrDisable(&dma, XAXIDMA_IRQ_ALL_MASK, XAXIDMA_DMA_TO_DEVICE);
    XAxiDma_IntrDisable(&dma, XAXIDMA_IRQ_ALL_MASK, XAXIDMA_DEVICE_TO_DMA);

    init_constants();

    printf("\r\nblock   MSE (dB)   hw == ref\r\n");
    for (int b = 0; b < NB; b++) {
        double mse;
        int same = 1;

        XTime_GetTime(&t0);
        mse = hw_block(b);                    /* accelerator */
        XTime_GetTime(&t1);
        hw_t += t1 - t0;

        XTime_GetTime(&t0);
        ref_block(b, g_sum);                  /* ARM reference, same maths */
        XTime_GetTime(&t1);
        arm_t += t1 - t0;

        for (int k = 0; k < P; k++)
            if (w_buf[k * 8] != ref_w[k]) same = 0;
        if (!same) bad_blocks++;
        if (b < 5 || b % (NB / 10 ? NB / 10 : 1) == 0 || b == NB - 1 || !same)
            printf("%5d   %8.1f   %s\r\n", b, db(mse), same ? "yes" : "NO");
    }

    printf("\r\ntap   learned w (hw)   reference   expected (Python)   true channel h\r\n");
    for (int k = 0; k < P; k++)
        printf("%3d   %12.5f   %9.5f   %13.5f   %16.5f\r\n", k,
               w_buf[k * 8] / 32768.0, ref_w[k] / 32768.0, lms_w_expect[k] / 32768.0,
               LMS_HAVE_H ? lms_h[k] / 32768.0 : 0.0);

    int py_ok = 1;
    for (int k = 0; k < P; k++) if (w_buf[k * 8] != lms_w_expect[k]) py_ok = 0;

    printf("\r\nhardware vs ARM reference : %s (%d of %d blocks differ)\r\n",
           bad_blocks ? "FAIL" : "PASS", bad_blocks, NB);
    printf("hardware vs Python model  : %s\r\n", py_ok ? "PASS (bit-exact)" : "FAIL");
    printf("accelerator multiplies    : %lu, PE-array cycles %lu (%.1f us at 100 MHz)\r\n",
           (unsigned long)n_mmul, (unsigned long)hw_cycles, hw_cycles / 100.0);
    printf("multiplies that saturated : %lu\r\n", (unsigned long)sat_steps);
    printf("time, hardware (incl. DMA): %.1f us  (%.2f us per block)\r\n",
           1e6 * (double)hw_t / COUNTS_PER_SECOND, 1e6 * (double)hw_t / COUNTS_PER_SECOND / NB);
    printf("time, ARM only            : %.1f us  (%.2f us per block)\r\n",
           1e6 * (double)arm_t / COUNTS_PER_SECOND, 1e6 * (double)arm_t / COUNTS_PER_SECOND / NB);
    printf("===== done =====\r\n");
    return 0;
}
