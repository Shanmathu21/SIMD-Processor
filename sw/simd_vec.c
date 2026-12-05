/* ==========================================================================
 * simd_vec.c - element-wise vector ops on any length, see simd_vec.h
 *
 * Padding is done here, in software: the hardware only ever sees whole rows.
 *   n = 4    -> 1 row  (4 values + 4 zeros)          on v2.9
 *   n = 4    -> 8 rows (4 values + 60 zeros)          on v2.5 .. v2.8
 *   n = 1000 -> 125 rows; n = 4096 -> 512 rows = 248 + 248 + 16 (3 pieces)
 * A piece is at most 248 rows because CFG M, N are 8-bit (CFG 8 x rows).
 * ========================================================================== */
#include <string.h>
#include "simd_drv.h"
#include "simd_isa.h"
#include "simd_vec.h"

#define VEC_ROWS_MAX  (SIMD_VEC_MAX / 8)        /* 512 BRAM rows              */
#define VEC_PIECE     248                       /* rows per CFG 8 x rows      */
#define VEC_TMO_US    1000000u

/* row-aligned staging buffers: the DMA needs 16-byte aligned addresses and
 * whole rows; the caller's arrays can then have any length and alignment  */
static int16_t vx[SIMD_VEC_MAX] __attribute__((aligned(64)));
static int16_t vy[SIMD_VEC_MAX] __attribute__((aligned(64)));
static int16_t vz[SIMD_VEC_MAX] __attribute__((aligned(64)));

/* rows the hardware must process: whole rows on v2.9, whole 8x8 blocks before */
int simd_vec_rows(int n)
{
    int rows  = (n + 7) / 8;
    int group = simd_hw_minor() >= 9 ? 1 : 8;
    return (rows + group - 1) / group * group;
}

int simd_vec(int op, int q15, int16_t s, const int16_t *x, const int16_t *y, int16_t *z, int n)
{
    uint32_t prog[SIMD_VEC_PROG_WORDS];
    simd_prog_result_t r;
    int rows, words = 0, entry, depth, e;
    uint32_t fl = q15 ? F_Q15 : 0u;

    if (n <= 0 || n > SIMD_VEC_MAX || !x || !y || !z) return SIMD_E_ARG;
    if (op != OP_VADD && op != OP_VSUB && op != OP_VMUL && op != OP_VAXPY) return SIMD_E_ARG;
    if (q15 && (op == OP_VADD || op == OP_VSUB)) return SIMD_E_ARG;   /* no Q15 add */
    if (simd_hw_minor() < 5) return SIMD_E_NOPROG;                     /* no vector lanes */
    depth = simd_prog_supported();
    if (depth < SIMD_VEC_PROG_WORDS) return SIMD_E_NOPROG;

    /* 1. pad: real values, then zeros up to the last processed row */
    rows = simd_vec_rows(n);
    memcpy(vx, x, (size_t)n * sizeof(int16_t));
    memcpy(vy, y, (size_t)n * sizeof(int16_t));
    memset(vx + n, 0, (size_t)(rows * 8 - n) * sizeof(int16_t));
    memset(vy + n, 0, (size_t)(rows * 8 - n) * sizeof(int16_t));

    /* 2. x -> Matrix A rows 0.., y -> Matrix B rows 0.. */
    if ((e = simd_load(SIMD_MAT_A, vx, rows, 0)) != SIMD_OK) return e;
    if ((e = simd_load(SIMD_MAT_B, vy, rows, 0)) != SIMD_OK) return e;

    /* 3. program: (SETS), then CFG 8 x piece + Vop for each piece, END.
     *    Piece starts are multiples of 248 rows = whole slots.            */
    if (op == OP_VAXPY) prog[words++] = I_SETS(s);
    for (int r0 = 0; r0 < rows; r0 += VEC_PIECE) {
        int pr = rows - r0 < VEC_PIECE ? rows - r0 : VEC_PIECE;
        prog[words++] = I_CFG(8, pr, 8);                       /* M x N = 8 x pr = pr rows */
        prog[words++] = I_VOP(op, fl, MEM_C, r0, MEM_A, r0, MEM_B, r0);
    }
    prog[words++] = I_END();

    entry = depth - SIMD_VEC_PROG_WORDS;                       /* keep user programs at 0.. */
    if ((e = simd_prog_load_at(entry, prog, words)) != SIMD_OK) return e;
    e = simd_prog_run_at(entry, VEC_TMO_US);
    simd_prog_result(&r);
    if (e != SIMD_OK) return e;
    if (r.cause != 0) return SIMD_E_FAULT;

    /* 4. result rows back, then only the n real values to the caller */
    if ((e = simd_unload(vz, rows, 0)) != SIMD_OK) return e;
    memcpy(z, vz, (size_t)n * sizeof(int16_t));
    return SIMD_OK;
}
