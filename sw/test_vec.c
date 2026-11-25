/* ==========================================================================
 * test_vec.c - v2.5 board test: vector instructions on PE row 0
 *
 * Needs the v2.5 or v2.7 bitstream. Vitis: put THIS file, simd_drv.c, simd_drv.h,
 * simd_isa.h and mm_accel.h in src/ (no other main()). -O2, UART 115200.
 *
 * For VADD, VSUB, VMUL (Q15) and VAXPY (Q15, s = SETS) on two sizes
 * (512 values = 64 BRAM rows, 4096 values = 512 rows):
 *   x -> Matrix A (DMA 0), y -> Matrix B (DMA 1), program: CFG, (SETS), Vop, END
 *   result Matrix C -> DDR (DMA 0), every value compared with the ARM.
 * Prints: PE-side cycles of the program, hardware time with and without the
 * DMA transfers, and the ARM time for the same operation.
 * ========================================================================== */
#include <stdio.h>
#include <stdint.h>
#include "xil_cache.h"
#include "xtime_l.h"
#include "simd_drv.h"
#include "simd_isa.h"

#define MAXV  4096                         /* values (512 BRAM rows)  */
#define TMO   1000000u
#define MU    ((int16_t)-12345)            /* VAXPY scalar (Q15)      */

static int16_t X[MAXV] __attribute__((aligned(64)));
static int16_t Y[MAXV] __attribute__((aligned(64)));
static int16_t Z[MAXV] __attribute__((aligned(64)));
static int16_t R[MAXV];

static double us(XTime t) { return 1e6 * (double)t / COUNTS_PER_SECOND; }

static inline int16_t sat16(int64_t v) { return v > 32767 ? 32767 : (v < -32768 ? -32768 : (int16_t)v); }

/* ARM reference, the same maths as the lanes */
static void ref(int op, int n)
{
    for (int i = 0; i < n; i++) {
        int64_t x = X[i], y = Y[i], r;
        switch (op) {
        case OP_VADD: r = x + y; break;
        case OP_VSUB: r = x - y; break;
        case OP_VMUL: r = (x * y + 16384) >> 15; break;                        /* Q15 */
        default:      r = ((int64_t)MU * x + (y << 15) + 16384) >> 15; break;  /* VAXPY Q15 */
        }
        R[i] = sat16(r);
    }
}

static const char *name(int op)
{
    return op == OP_VADD ? "VADD " : op == OP_VSUB ? "VSUB " : op == OP_VMUL ? "VMUL " : "VAXPY";
}

/* one vector instruction on n values; returns 1 if bit-exact */
static int run(int op, int n)
{
    uint32_t prog[4];
    int words = 0, bad = 0, e;
    int rows = n / 8, m = 64, nn = n / 64;                     /* block 64 x (n/64) */
    simd_prog_result_t r;
    XTime t0, t1, t2, t3, ta0, ta1;

    prog[words++] = I_CFG(m, nn, 8);
    if (op == OP_VAXPY) prog[words++] = I_SETS((uint16_t)MU);
    prog[words++] = (op == OP_VADD)  ? I_VADD(MEM_C, 0, MEM_A, 0, MEM_B, 0) :
                    (op == OP_VSUB)  ? I_VSUB(MEM_C, 0, MEM_A, 0, MEM_B, 0) :
                    (op == OP_VMUL)  ? I_VMUL(F_Q15, MEM_C, 0, MEM_A, 0, MEM_B, 0) :
                                       I_VAXPY(F_Q15, MEM_C, 0, MEM_A, 0, MEM_B, 0);
    prog[words++] = I_END();
    if ((e = simd_prog_load(prog, words)) != SIMD_OK) { printf("prog load: %s\r\n", simd_strerror(e)); return 0; }

    for (int i = 0; i < n; i++) Z[i] = 0x7777;
    XTime_GetTime(&t0);
    if ((e = simd_load_start(SIMD_MAT_A, X, rows, 0)) != SIMD_OK ||
        (e = simd_load_start(SIMD_MAT_B, Y, rows, 0)) != SIMD_OK ||
        (e = simd_wait(SIMD_EV_LOAD, TMO)) != SIMD_OK) { printf("load: %s\r\n", simd_strerror(e)); return 0; }
    XTime_GetTime(&t1);
    if ((e = simd_prog_run(TMO)) != SIMD_OK) { printf("run: %s\r\n", simd_strerror(e)); return 0; }
    XTime_GetTime(&t2);
    simd_prog_result(&r);
    if ((e = simd_unload(Z, rows, 0)) != SIMD_OK) { printf("unload: %s\r\n", simd_strerror(e)); return 0; }
    XTime_GetTime(&t3);

    XTime_GetTime(&ta0);
    ref(op, n);
    XTime_GetTime(&ta1);

    for (int i = 0; i < n; i++) if (Z[i] != R[i]) { if (bad < 3) printf("    [%d] hw %d arm %d\r\n", i, Z[i], R[i]); bad++; }
    printf("  %s %4d values: %s  %4lu cycles (%6.2f us)  run %6.2f us  with DMA %6.2f us  ARM %7.2f us%s\r\n",
           name(op), n, bad ? "FAIL" : "PASS", (unsigned long)r.cycles, r.cycles / 125.0,
           us(t2 - t1), us(t3 - t0), us(ta1 - ta0), (r.status & 0x8u) ? "  (SAT)" : "");
    return bad == 0;
}

int main(void)
{
    int pass = 0, total = 0, e;
    static const int ops[4] = { OP_VADD, OP_VSUB, OP_VMUL, OP_VAXPY };
    static const int sizes[2] = { 512, 4096 };

    printf("\r\n===== v2.5: vector instructions on PE row 0 =====\r\n");
    if ((e = simd_init()) != SIMD_OK) { printf("simd_init: %s\r\n", simd_strerror(e)); return 1; }
    printf("HWCFG 0x%08lx (expect 0x007d0205 v2.5, 0x007d0207 v2.7, 0x007d0208 v2.8)\r\n",
           (unsigned long)mm_rd(MM_HWCFG));
    if (simd_hw_minor() < 5) {                     /* feature level 5 = lanes, 7 = lanes + loops */
        printf("needs the v2.5 or v2.7 bitstream (vector lanes)\r\n");
        return 1;
    }

    for (int i = 0; i < MAXV; i++) {
        X[i] = (int16_t)((i * 37 % 40001) - 20000);
        Y[i] = (int16_t)((i * 53 % 40001) - 20000);
    }
    Xil_DCacheFlushRange((UINTPTR)X, sizeof(X));
    Xil_DCacheFlushRange((UINTPTR)Y, sizeof(Y));

    for (int s = 0; s < 2; s++)
        for (int o = 0; o < 4; o++) { total++; pass += run(ops[o], sizes[s]); }

    printf("===== %d passed, %d failed =====\r\n", pass, total - pass);
    return 0;
}
