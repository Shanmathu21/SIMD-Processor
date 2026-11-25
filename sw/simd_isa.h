/* ==========================================================================
 * simd_isa.h - instruction encoding for program mode
 *              (v2.2; MOV in v2.4; LOOP, WAIT, SIGNAL, PP in v2.7;
 *               SETS and the vector ops VADD, VSUB, VMUL, VAXPY in v2.5)
 *              matches rtl/mm_prog_ctrl.v
 *
 *   31    28 27    24 23      16 15       8 7        0
 *  +--------+--------+----------+----------+----------+
 *  |  OPC   | FLAGS  |    RD    |   RS1    |   RS2    |
 *  +--------+--------+----------+----------+----------+
 *  memory operand = {MEM[1:0], SLOT[5:0]},  SLOT = BRAM row / 8
 *
 * Example (C = A * B, 16x16x16, Q15):
 *     static const uint32_t prog[] = {
 *         I_CFG(16, 16, 16),
 *         I_MMUL(F_Q15, 0, 0, 0),        // C row 0 = A row 0 * B row 0
 *         I_MOV(MEM_B, 256, MEM_C, 0, 32),   // v2.4: B rows 256.. <- C rows 0..31
 *         I_MMUL(F_Q15, 64, 0, 256),     // uses the first result, no DMA
 *         I_END()
 *     };
 * Rows passed to I_MMUL / I_MOV (and the MOV row count) must be multiples of 8.
 * ========================================================================== */
#ifndef SIMD_ISA_H
#define SIMD_ISA_H

#include <stdint.h>

/* ---------------------------------------------------------------- opcodes */
#define OP_TRAP     0x0u    /* illegal instruction (empty memory)          */
#define OP_END      0x1u    /* stop, interrupt                             */
#define OP_CFG      0x2u    /* M = RD, N = RS1, K = RS2                    */
#define OP_SETS     0x3u    /* scalar register RD = {RS1,RS2}  (v2.5)      */
#define OP_MOV      0x4u    /* RD <- RS1, RS2 slots of 8 rows   (v2.4)     */
#define OP_VADD     0x5u    /* RD = RS1 + RS2      element-wise (v2.5)     */
#define OP_VSUB     0x6u    /* RD = RS1 - RS2                              */
#define OP_VMUL     0x7u    /* RD = RS1 * RS2      (F_Q15)                 */
#define OP_VAXPY    0x8u    /* RD = RS1 + s * RS2  (F_Q15, s = F_SREG(n))  */
#define OP_VPERM    0x9u    /* reserved (v2.5)                             */
#define OP_MMUL     0xAu    /* C[RD] = A[RS1] * B[RS2]                     */
#define OP_MTRANS   0xBu    /* reserved                                    */
#define OP_LOOP     0xCu    /* repeat up to address RS1, RD times  (v2.7)  */
#define OP_WAIT     0xDu    /* wait for event RD                  (v2.7)  */
#define OP_SIGNAL   0xEu    /* interrupt, keep running            (v2.7)  */

/* ---------------------------------------------------------------- MMUL flags */
#define F_Q15       0x1u    /* round, >> 15, saturate (else integer)       */
#define F_TA        0x2u    /* A stored transposed (K x M)                 */
#define F_ACC       0x4u    /* MMUL: reserved, must be 0                   */
#define F_SREG(n)   (((uint32_t)(n) & 3u) << 1)   /* VAXPY: scalar register n */
#define F_PP        0x8u    /* v2.7: ping/pong (MMUL, MOV) - see I_LOOP    */

/* ---------------------------------------------------------------- memories */
#define MEM_A       0u
#define MEM_B       1u
#define MEM_C       2u
#define MEM_S       3u      /* scalar registers (later)                    */

/* ---------------------------------------------------------------- exception causes (EXC_CAUSE) */
#define EXC_NONE    0u
#define EXC_ILLEGAL 1u      /* TRAP or opcode not implemented              */
#define EXC_OPERAND 2u      /* wrong memory in an operand / reserved flags,
                               MOV with source = destination or scalar mem */
#define EXC_SIZE    3u      /* bad M/N/K or a matrix does not fit,
                               MOV of 0 slots or past the end of a memory  */
#define EXC_PC      4u      /* ran past the last instruction without END   */
#define EXC_ABORT   5u      /* PROG_CTRL.ABORT                             */
#define EXC_LOOP    6u      /* v2.7: 5th nested LOOP / bad nesting         */
#define EXC_TIMEOUT 7u      /* v2.7: WAIT timed out                        */

/* ---------------------------------------------------------------- v2.7 events and ping/pong */
#define EV_LOAD_A   6u      /* event: a DMA transfer into Matrix A finished */
#define EV_LOAD_B   7u      /* event: a DMA transfer into Matrix B finished */
#define PP_A        1u      /* LOOP ping/pong mask: these memories switch  */
#define PP_B        2u      /*   to the other half (row + 256) on every    */
#define PP_C        4u      /*   second pass for instructions with F_PP    */

/* ---------------------------------------------------------------- encoding */
#define SIMD_ENC(op, fl, rd, rs1, rs2) \
    ((((uint32_t)(op)  & 0xFu) << 28) | (((uint32_t)(fl)  & 0xFu) << 24) | \
     (((uint32_t)(rd)  & 0xFFu) << 16) | (((uint32_t)(rs1) & 0xFFu) << 8) | \
      ((uint32_t)(rs2) & 0xFFu))

#define SIMD_OPND(mem, row)        ((((uint32_t)(mem) & 3u) << 6) | (((uint32_t)(row) >> 3) & 0x3Fu))

#define I_END()                    SIMD_ENC(OP_END, 0, 0, 0, 0)
#define I_CFG(m, n, k)             SIMD_ENC(OP_CFG, 0, (m), (n), (k))
#define I_MMUL(fl, c_row, a_row, b_row) \
    SIMD_ENC(OP_MMUL, (fl), SIMD_OPND(MEM_C, c_row), SIMD_OPND(MEM_A, a_row), SIMD_OPND(MEM_B, b_row))
/* v2.4: copy 'rows' rows (multiple of 8, at most 512) inside the PL,
 * any memory to any other memory (MEM_A, MEM_B, MEM_C), one row per clock */
#define I_MOV(dst_mem, dst_row, src_mem, src_row, rows) \
    SIMD_ENC(OP_MOV, 0, SIMD_OPND(dst_mem, dst_row), SIMD_OPND(src_mem, src_row), (uint32_t)(rows) >> 3)
#define I_MOV_PP(dst_mem, dst_row, src_mem, src_row, rows) \n    SIMD_ENC(OP_MOV, F_PP, SIMD_OPND(dst_mem, dst_row), SIMD_OPND(src_mem, src_row), (uint32_t)(rows) >> 3)

/* v2.7: repeat the instructions after the LOOP up to and including address
 * end_pc, 'count' times (1..255); 4 levels of nesting. pp = PP_A|PP_B|PP_C:
 * memories whose F_PP operands use the upper half on the 2nd, 4th, ... pass */
#define I_LOOP(count, end_pc, pp)  SIMD_ENC(OP_LOOP, (pp), (count), (end_pc), 0)
/* wait for event ev (0-5 set by the ARM, EV_LOAD_A / EV_LOAD_B by the DMA);
 * timeout in units of 1024 clocks (8.2 us at 125 MHz), 0 = wait forever */
#define I_WAIT(ev, tmo) SIMD_ENC(OP_WAIT, 0, (ev), ((uint32_t)(tmo) >> 8) & 0xFFu, (uint32_t)(tmo) & 0xFFu)
/* set SIG_FLAGS bit n, count SIG_COUNT, interrupt the ARM, keep running */
#define I_SIGNAL(n)     SIMD_ENC(OP_SIGNAL, 0, (n), 0, 0)

/* ---------------------------------------------------------------- v2.5 vector unit
 * Element-wise on the M x N values set by CFG (M*N/8 BRAM rows, 8 lanes
 * each), int16 with saturation. Operands: SIMD_OPND(mem, row) for a memory,
 * SIMD_SREG(n) for scalar register n broadcast to every lane (sources only).
 * Fastest (1 row per clock) when the three operands are in three different
 * memories; 2 or 3 clocks per row when they share a memory. Source and
 * destination ranges must be identical (in place) or disjoint.
 *   I_SETS(1, -1365)                                 s1 = -0.0417 (Q15)
 *   I_VAXPY(F_Q15, 1, SIMD_OPND(MEM_B, 0), SIMD_OPND(MEM_B, 0), SIMD_OPND(MEM_C, 256))
 *                                                    B[0..] += s1 * C[256..]   */
#define SIMD_SREG(n)    ((3u << 6) | ((uint32_t)(n) & 3u))
#define I_SETS(n, v)    SIMD_ENC(OP_SETS, 0, (n), ((uint32_t)(v) >> 8) & 0xFFu, (uint32_t)(v) & 0xFFu)
#define I_VADD(fl, d, s1, s2)  SIMD_ENC(OP_VADD, (fl), (d), (s1), (s2))
#define I_VSUB(fl, d, s1, s2)  SIMD_ENC(OP_VSUB, (fl), (d), (s1), (s2))
#define I_VMUL(fl, d, s1, s2)  SIMD_ENC(OP_VMUL, (fl), (d), (s1), (s2))
#define I_VAXPY(fl, n, d, s1, s2) \n    SIMD_ENC(OP_VAXPY, ((fl) & (F_Q15 | F_PP)) | F_SREG(n), (d), (s1), (s2))

#endif
