/* ==========================================================================
 * simd_vec.h - element-wise vector ops on ANY length (1 .. 4096 values)
 *
 * The hardware lanes work on whole BRAM rows of 8 values (v2.9; on older
 * bitstreams only on whole 8x8 blocks = 8 rows). This layer hides that:
 *   1. copies x and y into row-aligned buffers and pads them with zeros
 *      up to the next whole row (or 8 rows on bitstreams before v2.9),
 *   2. loads them by DMA (x -> Matrix A, y -> Matrix B, from row 0),
 *   3. runs one small program: (SETS) + CFG + Vop per piece of at most
 *      248 rows + END, written at the END of the instruction memory,
 *   4. unloads the result rows from Matrix C (row 0) and copies only the
 *      first n values to z.
 * The padding lanes compute 0 op 0 = 0 (no saturation) and are dropped.
 *
 * Example: 4 x 1 vectors  ->  1 row of 8 (4 values + 4 zeros)  ->  4 results.
 *
 * Uses BRAM rows 0 .. rows-1 of A, B and C and the last SIMD_VEC_PROG_WORDS
 * words of the instruction memory: do not call it while a program is running.
 * Needs simd_init() first and a bitstream with vector lanes (v2.5 or later).
 * Works with the board driver (simd_drv.c) and with the PC model (sw/host).
 * ========================================================================== */
#ifndef SIMD_VEC_H
#define SIMD_VEC_H

#include <stdint.h>
#include "simd_isa.h"

#define SIMD_VEC_MAX        4096    /* values: 512 BRAM rows                  */
#define SIMD_VEC_PROG_WORDS 8       /* SETS + 3 x (CFG + Vop) + END           */

/* op = OP_VADD, OP_VSUB, OP_VMUL or OP_VAXPY (simd_isa.h)
 * q15 = 1: VMUL / VAXPY in Q15 (round, >> 15, saturate); must be 0 for VADD / VSUB
 * s   = scalar for VAXPY (z = s * x + y), ignored otherwise
 * n   = 1 .. SIMD_VEC_MAX; x, y, z may be any int16_t arrays (no alignment)
 * returns SIMD_OK or a SIMD_E_* code (simd_drv.h); SIMD_E_FAULT if the
 * program stopped with an exception (simd_prog_result() has the cause)    */
int simd_vec(int op, int q15, int16_t s, const int16_t *x, const int16_t *y, int16_t *z, int n);

static inline int simd_vadd(const int16_t *x, const int16_t *y, int16_t *z, int n)
{ return simd_vec(OP_VADD, 0, 0, x, y, z, n); }
static inline int simd_vsub(const int16_t *x, const int16_t *y, int16_t *z, int n)
{ return simd_vec(OP_VSUB, 0, 0, x, y, z, n); }
static inline int simd_vmul(int q15, const int16_t *x, const int16_t *y, int16_t *z, int n)
{ return simd_vec(OP_VMUL, q15, 0, x, y, z, n); }
static inline int simd_vaxpy(int q15, int16_t s, const int16_t *x, const int16_t *y, int16_t *z, int n)
{ return simd_vec(OP_VAXPY, q15, s, x, y, z, n); }

/* rows the hardware processes for n values (after padding), for reports */
int simd_vec_rows(int n);

#endif
