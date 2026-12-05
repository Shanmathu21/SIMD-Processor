/* ==========================================================================
 * test_vec_any.c - vector ops on ANY length through simd_vec (software padding)
 *
 * Vitis: put THIS file, simd_vec.c, simd_vec.h, simd_drv.c, simd_drv.h,
 * simd_isa.h and mm_accel.h in src/ (no other main()). -O2, UART 115200.
 * PC model:  gcc -O2 -Isw/host/include -Isw sw/test_vec_any.c sw/simd_vec.c
 *                sw/host/simd_host.c -o vec_any_host
 *
 *   TEST 1  4 x 1 example: x + y on 4 values, printed in full
 *   TEST 2  VADD, VSUB, VMUL (Q15), VAXPY (Q15) on lengths 1 .. 4096,
 *           including 1, 4, 5, 7, 9, 63, 65, 1000, 2056, 4095: every value
 *           compared with the ARM, and the word after the last result checked
 *           (the padding must never reach the caller's array)
 * Works on every bitstream with vector lanes (v2.5 and later); on v2.9 a
 * short vector costs 1 row, before v2.9 it is padded to 8 rows.
 * ========================================================================== */
#include <stdio.h>
#include <stdint.h>
#include "simd_drv.h"
#include "simd_isa.h"
#include "simd_vec.h"

#define MAXV   SIMD_VEC_MAX
#define MU     ((int16_t)-12345)
#define CANARY ((int16_t)0x5A5A)

static int16_t X[MAXV], Y[MAXV], Z[MAXV + 8], R[MAXV];

static inline int16_t sat16(int64_t v) { return v > 32767 ? 32767 : (v < -32768 ? -32768 : (int16_t)v); }

static void ref(int op, int n)                      /* the same maths as the lanes */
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

static int run(int op, int n)                       /* 1 = bit-exact, nothing written past n */
{
    int e, bad = 0;
    for (int i = 0; i < MAXV + 8; i++) Z[i] = CANARY;
    e = simd_vec(op, op == OP_VMUL || op == OP_VAXPY, MU, X, Y, Z, n);
    if (e != SIMD_OK) { printf("  %s n = %4d: %s\r\n", name(op), n, simd_strerror(e)); return 0; }
    ref(op, n);
    for (int i = 0; i < n; i++) if (Z[i] != R[i]) { if (bad++ < 3) printf("    [%d] got %d exp %d\r\n", i, Z[i], R[i]); }
    if (Z[n] != CANARY) { bad++; printf("    value written after the last result\r\n"); }
    if (bad) printf("  %s n = %4d: FAIL (%d bad)\r\n", name(op), n, bad);
    return bad == 0;
}

int main(void)
{
    static const int ops[4] = { OP_VADD, OP_VSUB, OP_VMUL, OP_VAXPY };
    static const int lens[] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 15, 16, 17, 24, 63, 64, 65, 100,
                                255, 256, 1000, 1984, 1985, 2047, 2048, 2056, 3000, 4072, 4095, 4096 };
    int pass = 0, total = 0, e;
    uint32_t seed = 12345u;

    printf("\r\n===== simd_vec: vector ops on any length (software padding) =====\r\n");
    if ((e = simd_init()) != SIMD_OK) { printf("simd_init: %s\r\n", simd_strerror(e)); return 1; }
    printf("hardware minor %d: a short vector is padded to %d row(s)\r\n",
           simd_hw_minor(), simd_vec_rows(1));
    if (simd_hw_minor() < 5) { printf("needs a bitstream with vector lanes (v2.5 or later)\r\n"); return 1; }

    for (int i = 0; i < MAXV; i++) {
        seed = seed * 1103515245u + 12345u;  X[i] = (int16_t)(seed >> 16);
        seed = seed * 1103515245u + 12345u;  Y[i] = (int16_t)(seed >> 16);
    }

    /* TEST 1: the 4 x 1 case */
    {
        int16_t a[4] = { 100, -200, 300, 32000 }, b[4] = { 5, 6, -7, 1000 }, c[4];
        total++;
        e = simd_vadd(a, b, c, 4);
        printf("TEST 1  4 x 1 VADD -> %d row(s): [%d %d %d %d] + [%d %d %d %d] = [%d %d %d %d]",
               simd_vec_rows(4), a[0], a[1], a[2], a[3], b[0], b[1], b[2], b[3], c[0], c[1], c[2], c[3]);
        if (e == SIMD_OK && c[0] == 105 && c[1] == -194 && c[2] == 293 && c[3] == 32767) {
            printf("  PASS (last one saturated)\r\n");  pass++;
        } else printf("  FAIL (%s)\r\n", simd_strerror(e));
    }

    /* TEST 2: every op on many lengths */
    {
        int p0 = pass, t0 = total;
        for (unsigned l = 0; l < sizeof(lens) / sizeof(lens[0]); l++)
            for (int o = 0; o < 4; o++) { total++; pass += run(ops[o], lens[l]); }
        printf("TEST 2  4 ops x %d lengths (1 .. 4096): %d of %d bit-exact%s\r\n",
               (int)(sizeof(lens) / sizeof(lens[0])), pass - p0, total - t0,
               pass - p0 == total - t0 ? "  PASS" : "  FAIL");
    }

    printf("===== %d passed, %d failed =====\r\n", pass, total - pass);
    return 0;
}
