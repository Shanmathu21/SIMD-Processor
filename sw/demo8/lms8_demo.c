/* ==========================================================================
 * lms8_demo.c - Block-LMS on the accelerator with ONE 8-sample input vector
 *               and an 8-tap channel, all data written right here in the code
 *               (no Python, no lms_data.h).
 *
 * Vitis: app "lms_demo8", src/ = this file + mm_accel.h. UART 115200.
 * To try other numbers: change X8 / H below, Ctrl+S, build, Run.
 *
 * The problem: an unknown 8-tap filter (channel) h turns the input x into
 * the desired signal d = h * x. The adaptive filter w must find h from x and
 * d only. x = your 8 samples repeated; every block uses 8 new samples, so
 * every matrix is 8 x 8 and r, g, w are vectors of 8 values.
 *
 * Each block = 3 multiplies on the accelerator (Q15):
 *   step 1  r = X^T w - d   (error, = -e)    MMUL with TA, A = [X ; d ; 0]
 *   step 2  g = X r         (gradient)       MMUL
 *   step 3  w = w - mu g    (update)         MMUL [I/2 I/2 -mu*I] [w ; w ; g]
 * X is the 8 x 8 tap-delay matrix X[k][j] = x[n0 + j - k].
 *
 * Output: block 0 step by step (hardware next to ARM), the error falling,
 * and the learned w next to the true h. Every block is checked bit-exact
 * against the ARM doing the same integer maths.
 * ========================================================================== */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "xil_cache.h"
#include "xtime_l.h"
#include "mm_accel.h"

/* ------------------------------------------------------------ EDIT HERE */
static const double X8[8] = { 0.40, -0.20, 0.10, 0.30, -0.15, 0.25, 0.05, -0.30 };  /* input, -1..1   */
static const double H[8]  = { 0.50, -0.30, 0.20, 0.10, -0.10, 0.05, 0.00, 0.00 };  /* channel to find */
#define NB       1000      /* blocks (weight updates) of 8 samples each           */
#define MU_Q15   0         /* step size in Q15; 0 = automatic (2 / (8*8*mean(x^2))) */
/* ----------------------------------------------------------------------- */

#define P   8                         /* taps                       */
#define L   8                         /* samples per block          */
#define KX  (P + 8)                   /* rows of [X ; d ; 0]        */
#define K3  (3 * P)                   /* K of step 3                */
#define N   (P - 1 + NB * L)          /* samples needed             */

/* BRAM rows (8 values per row) */
#define XA_BASE  0                    /* A: [X ; d ; 0]   16 rows   */
#define A3_BASE  480                  /* A: step-3 matrix 24 rows   */
#define W1_BASE  0                    /* B: w              8 rows   */
#define K1_BASE  8                    /* B: [-1 ; 0]       8 rows   */
#define R_BASE   16                   /* B: r              8 rows   */
#define U_BASE   24                   /* B: [w ; w ; g]   24 rows   */
#define C1_BASE  0                    /* C: r */
#define C2_BASE  256                  /* C: g */
#define C3_BASE  384                  /* C: new w */

static int16_t x[N], d[N], hq[P];
static int muq;
static int16_t xaug[KX * L]  __attribute__((aligned(64)));
static int16_t a3[P * K3]    __attribute__((aligned(64)));
static int16_t k1[8 * 8]     __attribute__((aligned(64)));
static int16_t w_hw[P * 8]   __attribute__((aligned(64)));   /* vectors: value in column 0 */
static int16_t r_hw[L * 8]   __attribute__((aligned(64)));
static int16_t g_hw[P * 8]   __attribute__((aligned(64)));
static int16_t w_ref[P], r_ref[L], g_ref[P];
static uint32_t cycles_total, sat_count;

static int16_t q15r(int64_t acc)                 /* what write-back does: round, >>15, saturate */
{
    acc = (acc + 16384) >> 15;
    return acc > 32767 ? 32767 : (acc < -32768 ? -32768 : (int16_t)acc);
}
static int16_t to_q15(double v)
{
    double s = v * 32768.0;
    long i = (long)(s >= 0 ? s + 0.5 : s - 0.5);
    return i > 32767 ? 32767 : (i < -32768 ? -32768 : (int16_t)i);
}
static double f(int16_t v) { return v / 32768.0; }

static int fail(const char *what)
{
    printf("\r\nERROR: %s (STATUS 0x%02lx)\r\n===== done =====\r\n", what, (unsigned long)mm_rd(MM_STATUS));
    while (1) ;
    return 1;
}

static void load(const int16_t *buf, int rows, int dest, int row)   /* DDR -> BRAM A (0) / B (1) */
{
    uint32_t dma = dest ? MM_DMA_B_BASE : MM_DMA_A_BASE;
    Xil_DCacheFlushRange((UINTPTR)buf, rows * 16);
    mm_wr(dest ? MM_LOAD_B_ADDR : MM_LOAD_A_ADDR, row);
    mm_dma_mm2s_start(dma, buf, rows * 16);
    if (mm_dma_mm2s_wait(dma) || (int)mm_rd(dest ? MM_LOAD_B_COUNT : MM_LOAD_A_COUNT) != rows)
        fail("DMA DDR -> BRAM");
}
static void unload(int16_t *buf, int rows, int row)                 /* BRAM C -> DDR */
{
    Xil_DCacheFlushRange((UINTPTR)buf, rows * 16);
    mm_dma_s2mm_start(MM_DMA_A_BASE, buf, rows * 16);
    mm_wr(MM_UNLOAD_ADDR, row);
    mm_wr(MM_UNLOAD_ROWS, rows);
    if (mm_dma_s2mm_wait(MM_DMA_A_BASE)) fail("DMA BRAM -> DDR");
    Xil_DCacheInvalidateRange((UINTPTR)buf, rows * 16);
}
static void mmul(int m, int n, int k, int a, int b, int c, uint32_t opt)
{
    uint32_t st;
    int t = 10000000;
    mm_wr(MM_DIM_M, m); mm_wr(MM_DIM_N, n); mm_wr(MM_DIM_K, k);
    mm_wr(MM_A_BASE, a); mm_wr(MM_B_BASE, b); mm_wr(MM_C_BASE, c);
    mm_wr(MM_OPTIONS, opt);
    mm_wr(MM_CTRL, 1);
    do { st = mm_rd(MM_STATUS); } while (!(st & MM_ST_DONE) && --t);
    if (!t || (st & MM_ST_ERR)) fail("multiply");
    if (st & MM_ST_SAT) sat_count++;
    cycles_total += mm_rd(MM_CYCLES);
}

/* one block on the accelerator; returns the error power of this block */
static double hw_block(int b)
{
    int n0 = P - 1 + b * L;
    double e2 = 0;
    load(w_hw, P, 1, W1_BASE);                    /* w for step 1 and twice for step 3 */
    load(w_hw, P, 1, U_BASE);
    load(w_hw, P, 1, U_BASE + P);
    for (int k = 0; k < P; k++) memcpy(&xaug[k * L], &x[n0 - k], L * 2);   /* X   */
    memcpy(&xaug[P * L], &d[n0], L * 2);                                  /* d   */
    memset(&xaug[(P + 1) * L], 0, 7 * L * 2);                             /* 0   */
    load(xaug, KX * L / 8, 0, XA_BASE);

    mmul(L, 8, KX, XA_BASE, W1_BASE, C1_BASE, MM_OPT_Q15 | MM_OPT_TA);    /* r = X^T w - d */
    unload(r_hw, L, C1_BASE);
    load(r_hw, L, 1, R_BASE);
    mmul(P, 8, L, XA_BASE, R_BASE, C2_BASE, MM_OPT_Q15);                  /* g = X r       */
    unload(g_hw, P, C2_BASE);
    load(g_hw, P, 1, U_BASE + 2 * P);
    mmul(P, 8, K3, A3_BASE, U_BASE, C3_BASE, MM_OPT_Q15);                 /* w = w - mu g  */
    unload(w_hw, P, C3_BASE);
    for (int j = 0; j < L; j++) e2 += f(r_hw[j * 8]) * f(r_hw[j * 8]);
    return e2 / L;
}

/* the same block on the ARM, same integer maths */
static void ref_block(int b)
{
    int n0 = P - 1 + b * L;
    for (int j = 0; j < L; j++) {
        int64_t acc = -32768LL * d[n0 + j];
        for (int k = 0; k < P; k++) acc += (int32_t)x[n0 + j - k] * w_ref[k];
        r_ref[j] = q15r(acc);
    }
    for (int k = 0; k < P; k++) {
        int64_t acc = 0;
        for (int j = 0; j < L; j++) acc += (int32_t)x[n0 + j - k] * r_ref[j];
        g_ref[k] = q15r(acc);
    }
    for (int k = 0; k < P; k++) w_ref[k] = q15r(32768LL * w_ref[k] - (int64_t)muq * g_ref[k]);
}

static double db(double v)                 /* 10*log10(v) without libm */
{
    int e2 = 0; double z, z2;
    if (v <= 1e-20) return -200.0;
    while (v >= 2.0) { v *= 0.5; e2++; }
    while (v < 1.0)  { v *= 2.0; e2--; }
    z = (v - 1.0) / (v + 1.0);  z2 = z * z;
    return 10.0 * (2.0 * z * (1 + z2 / 3 + z2 * z2 / 5 + z2 * z2 * z2 / 7 + z2 * z2 * z2 * z2 / 9)
                   + e2 * 0.69314718055994531) / 2.30258509299404568;
}

static void vec_line(const char *name, const int16_t *hw, int hw_stride, const int16_t *ref)
{
    int same = 1;
    printf("   %-8s hw :", name);
    for (int i = 0; i < 8; i++) printf(" %8.4f", f(hw[i * hw_stride]));
    printf("\r\n   %-8s ARM:", "");
    for (int i = 0; i < 8; i++) { printf(" %8.4f", f(ref[i])); if (hw[i * hw_stride] != ref[i]) same = 0; }
    printf("   %s\r\n", same ? "identical" : "DIFFERENT");
}

int main(void)
{
    static const double C8[8] = { 1, 0.70710678, 0, -0.70710678, -1, -0.70710678, 0, 0.70710678 };
    double var = 0, worst = 1e9;
    int bad_blocks = 0, dsat = 0;
    XTime t0, t1, thw = 0, tarm = 0;

    printf("\r\n===== LMS with one 8-sample vector on the accelerator =====\r\n");
    if (mm_rd(MM_INFO) != 0x4D080200u) return fail("INFO register wrong - FPGA not programmed?");
    if (mm_dma_init(MM_DMA_A_BASE, 1) || mm_dma_init(MM_DMA_B_BASE, 0)) return fail("DMA init");

    /* ---------------- data: x = X8 repeated, d = h * x (computed here, integer) */
    for (int k = 0; k < P; k++) hq[k] = to_q15(H[k]);
    for (int n = 0; n < N; n++) x[n] = to_q15(X8[n % 8]);
    for (int n = 0; n < N; n++) {
        int64_t acc = 0;
        for (int k = 0; k < P && k <= n; k++) acc += (int32_t)hq[k] * x[n - k];
        d[n] = q15r(acc);
        if (d[n] == 32767 || d[n] == -32768) dsat = 1;
    }
    for (int i = 0; i < 8; i++) var += f(x[i]) * f(x[i]);
    var /= 8;
    if (MU_Q15) muq = MU_Q15;
    else { double m = 2.0 / (L * P * var) * 32768.0; muq = m > 32767 ? 32767 : (int)(m + 0.5); }

    printf("input x (8 samples, repeated):");
    for (int i = 0; i < 8; i++) printf(" %6.3f", f(x[i]));
    printf("\r\nchannel h to find            :");
    for (int i = 0; i < 8; i++) printf(" %6.3f", f(hq[i]));
    printf("\r\ndesired d = h * x (block 0)  :");
    for (int i = 0; i < 8; i++) printf(" %6.3f", f(d[P - 1 + i]));
    printf("\r\nstep size mu = %.4f (Q15 %d), %d blocks of 8 samples\r\n", muq / 32768.0, muq, NB);

    /* all 8 frequencies must be present in x, otherwise h cannot be found */
    for (int k = 0; k < 8; k++) {
        double re = 0, im = 0;
        for (int n = 0; n < 8; n++) { re += f(x[n]) * C8[(n * k) % 8]; im += f(x[n]) * C8[((n * k) + 6) % 8]; }
        if (re * re + im * im < worst) worst = re * re + im * im;
    }
    if (worst < 1e-6) printf("WARNING: a frequency is missing in x (8-point DFT = 0): w cannot converge to h\r\n");
    if (dsat) printf("WARNING: d saturates (|h*x| >= 1): use smaller x or h\r\n");

    /* ---------------- constants in the BRAMs */
    memset(k1, 0, sizeof(k1));  k1[0] = -32768;                      /* -1.0 adds -d in step 1 */
    memset(a3, 0, sizeof(a3));
    for (int i = 0; i < P; i++) { a3[i * K3 + i] = 16384; a3[i * K3 + P + i] = 16384; a3[i * K3 + 2 * P + i] = (int16_t)-muq; }
    memset(w_hw, 0, sizeof(w_hw));  memset(w_ref, 0, sizeof(w_ref));  /* w starts at 0 */
    load(a3, P * K3 / 8, 0, A3_BASE);
    load(k1, 8, 1, K1_BASE);

    /* ---------------- run */
    for (int b = 0; b < NB; b++) {
        double mse;
        int same = 1;
        XTime_GetTime(&t0);  mse = hw_block(b);  XTime_GetTime(&t1);  thw += t1 - t0;
        XTime_GetTime(&t0);  ref_block(b);       XTime_GetTime(&t1);  tarm += t1 - t0;
        for (int k = 0; k < P; k++) if (w_hw[k * 8] != w_ref[k]) same = 0;
        for (int j = 0; j < L; j++) if (r_hw[j * 8] != r_ref[j]) same = 0;
        if (!same) bad_blocks++;

        if (b == 0) {
            printf("\r\nBLOCK 0 step by step (w starts at 0):\r\n");
            vec_line("r=Xw-d", r_hw, 8, r_ref);
            vec_line("g=X r", g_hw, 8, g_ref);
            vec_line("new w", w_hw, 8, w_ref);
            printf("\r\nblock   error power (dB)   hw == ARM\r\n");
        }
        if (b < 3 || b % 100 == 0 || b == NB - 1 || !same)
            printf("%5d   %16.1f   %s\r\n", b, db(mse), same ? "yes" : "NO");
    }

    printf("\r\ntap   learned w (hw)   ARM reference   true h    difference\r\n");
    for (int k = 0; k < P; k++)
        printf("%3d   %14.5f   %13.5f   %7.4f   %10.5f\r\n", k, f(w_hw[k * 8]), f(w_ref[k]), f(hq[k]),
               f(w_hw[k * 8]) - f(hq[k]));

    printf("\r\nhardware vs ARM : %s (%d of %d blocks differ)\r\n", bad_blocks ? "FAIL" : "PASS (bit-exact)", bad_blocks, NB);
    printf("multiplies      : %d, %lu PE-array cycles, %lu saturated\r\n",
           3 * NB, (unsigned long)cycles_total, (unsigned long)sat_count);
    printf("time            : hardware %.2f us/block (incl. 9 DMA transfers), ARM %.2f us/block\r\n",
           1e6 * (double)thw / COUNTS_PER_SECOND / NB, 1e6 * (double)tarm / COUNTS_PER_SECOND / NB);
    printf("===== done =====\r\n");
    return 0;
}
