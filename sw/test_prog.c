/* ==========================================================================
 * test_prog.c - v2.2 board test: programs in the instruction memory
 *
 * Needs the v2.2 bitstream (prog_ctrl block). Vitis 2020.1: NEW platform from
 * the new .xsa, empty application, src/ = test_prog.c + simd_drv.c +
 * simd_drv.h + simd_isa.h + mm_accel.h (no other main()). -O2, UART 115200.
 *
 *   TEST 1  one-MMUL program, bit-exact against the ARM
 *   TEST 2  three MMULs (24x16x32 Q15, 16x24x8 TA, 8x8x8 integer) in ONE
 *           program -> one interrupt, all three results bit-exact
 *   TEST 3  64x64x64 as a program vs register mode (cycle overhead)
 *   TEST 4  exceptions: illegal opcode, TRAP, bad size, does not fit,
 *           wrong operand memory, reserved flag, PC overflow, ABORT
 *   TEST 5  8 small multiplies: 8 register-mode STARTs (8 interrupts)
 *           vs one program (1 interrupt), same results, time compared
 *   TEST 6  register mode still works after programs
 *  v2.4 (skipped automatically on a v2.2 bitstream):
 *   TEST 7  C2 = A*(A*B): register mode with a DMA round trip vs one program
 *           with MOV C->B inside the PL - same result, time compared
 *   TEST 8  MOV in all six directions (A<->B, A<->C, B<->C)
 *   TEST 9  MOV exceptions (same memory, scalar memory, 0 rows, past the end)
 *   TEST 10 two programs resident in IMEM, started with simd_prog_run_at()
 * ========================================================================== */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "xil_cache.h"
#include "xtime_l.h"
#include "simd_drv.h"
#include "simd_isa.h"

#define NJ   8
#define MAXE 4096
#define TMO  200000u                         /* us */

typedef struct { int m, n, k, ta, q, a_row, b_row, c_row; } job_t;

static int16_t JA[NJ][MAXE] __attribute__((aligned(64)));   /* A as DMA'd (A or A^T) */
static int16_t JB[NJ][MAXE] __attribute__((aligned(64)));
static int16_t JC[NJ][MAXE] __attribute__((aligned(64)));   /* from the accelerator  */
static int16_t JR[NJ][MAXE];                                /* ARM reference         */

static int pass_count, fail_count;
static uint32_t rs = 20261125u;

static double us(XTime t) { return 1e6 * (double)t / COUNTS_PER_SECOND; }

static void result(const char *name, int ok)
{
    printf("%-50s %s\r\n", name, ok ? "PASS" : "FAIL");
    if (ok) pass_count++; else fail_count++;
}

static int check(int err, const char *what)
{
    if (err) printf("  %s: %s\r\n", what, simd_strerror(err));
    return err == SIMD_OK;
}

static int16_t rnd16(int amp)
{
    rs = rs * 1103515245u + 12345u;
    return (int16_t)((int)((rs >> 8) % (uint32_t)(2 * amp + 1)) - amp);
}

static int16_t sat16(int64_t x) { return x > 32767 ? 32767 : (x < -32768 ? -32768 : (int16_t)x); }

/* random A, B for job j and the ARM result (same rounding as write_back) */
static void job_make(int j, const job_t *b, int amp)
{
    for (int i = 0; i < b->m; i++)
        for (int kk = 0; kk < b->k; kk++) {
            int16_t a = rnd16(amp);
            if (b->ta) JA[j][kk * b->m + i] = a;
            else       JA[j][i * b->k + kk] = a;
        }
    for (int i = 0; i < b->k * b->n; i++) JB[j][i] = rnd16(amp);
    for (int i = 0; i < b->m; i++)
        for (int c = 0; c < b->n; c++) {
            int64_t acc = 0;
            for (int kk = 0; kk < b->k; kk++) {
                int16_t a = b->ta ? JA[j][kk * b->m + i] : JA[j][i * b->k + kk];
                acc += (int32_t)a * JB[j][kk * b->n + c];
            }
            JR[j][i * b->n + c] = b->q ? sat16((acc + 16384) >> 15) : sat16(acc);
        }
}

static int job_load(int j, const job_t *b)
{
    return check(simd_load_start(SIMD_MAT_A, JA[j], b->m * b->k / 8, b->a_row), "load A") &&
           check(simd_load_start(SIMD_MAT_B, JB[j], b->k * b->n / 8, b->b_row), "load B") &&
           check(simd_wait(SIMD_EV_LOAD, TMO), "wait load");
}

static int job_check(int j, const job_t *b)
{
    int n = b->m * b->n;
    if (!check(simd_unload(JC[j], n / 8, b->c_row), "unload")) return 0;
    if (memcmp(JC[j], JR[j], n * sizeof(int16_t)) != 0) {
        for (int i = 0; i < n; i++)
            if (JC[j][i] != JR[j][i]) {
                printf("  job %d: C[%d][%d] = %d, ARM %d\r\n", j, i / b->n, i % b->n, JC[j][i], JR[j][i]);
                break;
            }
        return 0;
    }
    return 1;
}

static uint32_t job_instr(const job_t *b)
{
    return I_MMUL((b->q ? F_Q15 : 0) | (b->ta ? F_TA : 0), b->c_row, b->a_row, b->b_row);
}

static void expect_fault(const char *name, const uint32_t *p, int n, uint32_t cause, uint32_t pc)
{
    simd_prog_result_t r;
    int e = simd_prog_load(p, n);
    if (e) { printf("  load: %s\r\n", simd_strerror(e)); result(name, 0); return; }
    e = simd_prog_run(TMO);
    simd_prog_result(&r);
    if (e != SIMD_E_FAULT || r.cause != cause || r.exc_pc != pc)
        printf("  got: %s, cause %lu (%s) at pc %lu; expected cause %lu at pc %lu\r\n",
               simd_strerror(e), (unsigned long)r.cause, simd_exc_name(r.cause),
               (unsigned long)r.exc_pc, (unsigned long)cause, (unsigned long)pc);
    result(name, e == SIMD_E_FAULT && r.cause == cause && r.exc_pc == pc);
}

/* ---------------------------------------------------------------- v2.4 helpers */
static int16_t ZERO[64] __attribute__((aligned(64)));       /* 8 BRAM rows of 0 */

/* HWCFG[7:0] = minor version: 4 or more = MOV / PROG_ENTRY present */
static int mov_supported(void) { return (mm_rd(MM_HWCFG) & 0xFFu) >= 4u; }

/* C = q15(A * B), row-major */
static void mul_ref(const int16_t *a, const int16_t *b, int16_t *c, int m, int n, int k)
{
    for (int i = 0; i < m; i++)
        for (int j = 0; j < n; j++) {
            int64_t acc = 0;
            for (int kk = 0; kk < k; kk++) acc += (int32_t)a[i * k + kk] * b[kk * n + j];
            c[i * n + j] = sat16((acc + 16384) >> 15);
        }
}

/* C rows [c_row, c_row + rows) = 0, done by the hardware (A x zero matrix),
 * so a later check cannot pass on old data. rows: multiple of 8, <= 248 */
static int clear_c(int c_row, int rows)
{
    simd_mmul_t op = { (uint32_t)rows, 8, 8, 0, 504, (uint32_t)c_row, MM_OPT_Q15 };
    return check(simd_load(SIMD_MAT_B, ZERO, 8, 504), "load zeros") &&
           check(simd_mmul(&op), "clear C");
}

/* unload C rows and compare with 'expect' (rows * 8 values) */
static int rows_equal(const char *what, int c_row, int rows, const int16_t *expect)
{
    int16_t *buf = JC[NJ - 1];
    if (!check(simd_unload(buf, rows, c_row), "unload")) return 0;
    for (int i = 0; i < rows * 8; i++)
        if (buf[i] != expect[i]) {
            printf("  %s: C row %d lane %d = %d, expected %d\r\n",
                   what, c_row + i / 8, i % 8, buf[i], expect[i]);
            return 0;
        }
    return 1;
}

int main(void)
{
    int err, ok, depth;
    simd_stats_t s0, s1;
    simd_prog_result_t r;
    XTime t0, t1;

    printf("\r\n===== v2.2: programs in the instruction memory =====\r\n");
    err = simd_init();
    if (err) { printf("simd_init: %s\r\n", simd_strerror(err)); return 1; }
    depth = simd_prog_supported();
    if (!depth) { printf("ERROR: %s\r\n", simd_strerror(SIMD_E_NOPROG)); return 1; }
    printf("instruction memory: %d words, PL clock %lu MHz\r\n\r\n", depth, (unsigned long)mm_clk_mhz());

    /* ---------------------------------------------------------- TEST 1 */
    {
        const job_t b = { 16, 16, 16, 0, 1, 0, 0, 0 };
        uint32_t p[] = { I_CFG(16, 16, 16), job_instr(&b), I_END() };
        job_make(0, &b, 6000);
        ok = job_load(0, &b) &&
             check(simd_prog_load(p, 3), "prog load") &&
             check(simd_prog_run(TMO), "prog run");
        simd_prog_result(&r);
        ok = ok && job_check(0, &b) && r.pc == 2;
        result("TEST 1  CFG + MMUL + END (16x16x16 Q15)", ok);
    }

    /* ---------------------------------------------------------- TEST 2 */
    {
        const job_t b[3] = {
            { 24, 16, 32, 0, 1,   0,   0,   0 },
            { 16, 24,  8, 1, 1, 128, 128,  64 },
            {  8,  8,  8, 0, 0, 256, 256, 128 },        /* integer, will saturate */
        };
        uint32_t p[7];
        int n = 0;
        ok = 1;
        for (int j = 0; j < 3; j++) {
            job_make(j, &b[j], j == 2 ? 200 : (j ? 6000 : 4000));
            ok = ok && job_load(j, &b[j]);
            p[n++] = I_CFG(b[j].m, b[j].n, b[j].k);
            p[n++] = job_instr(&b[j]);
        }
        p[n++] = I_END();
        simd_get_stats(&s0);
        ok = ok && check(simd_prog_load(p, n), "prog load") && check(simd_prog_run(TMO), "prog run");
        simd_get_stats(&s1);
        simd_prog_result(&r);
        for (int j = 0; j < 3; j++) ok = job_check(j, &b[j]) && ok;
        printf("  3 multiplies in %lu cycles, interrupts: program %lu, done %lu, SAT %lu\r\n",
               (unsigned long)r.cycles, (unsigned long)(s1.irq_prog - s0.irq_prog),
               (unsigned long)(s1.irq_done - s0.irq_done), (unsigned long)((r.status >> 3) & 1));
        ok = ok && (s1.irq_prog - s0.irq_prog) == 1 && s1.irq_done == s0.irq_done;
        result("TEST 2  3 MMULs, one interrupt, all bit-exact", ok);
    }

    /* ---------------------------------------------------------- TEST 3 */
    {
        const job_t b = { 64, 64, 64, 0, 1, 0, 0, 0 };
        const simd_mmul_t op = { 64, 64, 64, 0, 0, 0, MM_OPT_Q15 };
        uint32_t p[] = { I_CFG(64, 64, 64), job_instr(&b), I_END() };
        uint32_t reg_cycles;
        job_make(0, &b, 3000);
        ok = job_load(0, &b) && check(simd_mmul(&op), "register mmul");
        simd_get_stats(&s1);
        reg_cycles = s1.last_cycles;
        ok = ok && check(simd_prog_load(p, 3), "prog load") && check(simd_prog_run(TMO), "prog run");
        simd_prog_result(&r);
        ok = ok && job_check(0, &b);
        printf("  register mode %lu cycles, program %lu cycles (+%ld for fetch/decode/check)\r\n",
               (unsigned long)reg_cycles, (unsigned long)r.cycles, (long)r.cycles - (long)reg_cycles);
        result("TEST 3  64x64x64 program == ARM (bit-exact)", ok);
    }

    /* ---------------------------------------------------------- TEST 4 */
    {
        uint32_t p_ill[]  = { I_CFG(8, 8, 8), SIMD_ENC(OP_VPERM, 0, 0, 0, 0), I_END() };
        uint32_t p_trap[] = { I_CFG(8, 8, 8), 0u, I_END() };
        uint32_t p_size[] = { I_CFG(12, 8, 8), I_MMUL(F_Q15, 0, 0, 0), I_END() };
        uint32_t p_fit[]  = { I_CFG(64, 64, 64), I_MMUL(F_Q15, 8, 0, 0), I_END() };
        uint32_t p_mem[]  = { I_CFG(8, 8, 8),
                              SIMD_ENC(OP_MMUL, F_Q15, SIMD_OPND(MEM_A, 0), SIMD_OPND(MEM_A, 0), SIMD_OPND(MEM_B, 0)),
                              I_END() };
        uint32_t p_flag[] = { I_CFG(8, 8, 8), I_MMUL(F_Q15 | F_ACC, 0, 0, 0), I_END() };
        static uint32_t p_pc[256];
        static uint32_t p_long[24];
        int n = 0;

        expect_fault("TEST 4a illegal opcode (VPERM)-> ILLEGAL @1", p_ill,  3, EXC_ILLEGAL, 1);
        expect_fault("TEST 4b zero word -> TRAP / ILLEGAL @1",      p_trap, 3, EXC_ILLEGAL, 1);
        expect_fault("TEST 4c M = 12 -> SIZE @1",                   p_size, 3, EXC_SIZE,    1);
        expect_fault("TEST 4d 64x64 C from row 8 -> SIZE @1",       p_fit,  3, EXC_SIZE,    1);
        expect_fault("TEST 4e destination in Matrix A -> OPERAND",  p_mem,  3, EXC_OPERAND, 1);
        expect_fault("TEST 4f reserved flag ACC -> OPERAND @1",     p_flag, 3, EXC_OPERAND, 1);
        for (int i = 0; i < depth; i++) p_pc[i] = I_CFG(8, 8, 8);
        expect_fault("TEST 4g no END -> PC overflow",               p_pc, depth, EXC_PC, (uint32_t)(depth - 1));

        /* ABORT: 20 x 64^3 (~0.7 ms), abort after ~100 us. BRAM still holds TEST 3 data. */
        p_long[n++] = I_CFG(64, 64, 64);
        for (int i = 0; i < 20; i++) p_long[n++] = I_MMUL(F_Q15, 0, 0, 0);
        p_long[n++] = I_END();
        ok = check(simd_prog_load(p_long, n), "prog load") && check(simd_prog_start(), "prog start");
        XTime_GetTime(&t0);
        do XTime_GetTime(&t1); while (us(t1 - t0) < 100.0);
        ok = ok && (mm_rd(MM_PROG_STATUS) & MM_PS_RUNNING);
        simd_prog_abort();
        err = simd_wait(SIMD_EV_PROG, TMO);
        simd_prog_result(&r);
        printf("  aborted at pc %lu after %lu of 20 multiplies, %lu cycles\r\n",
               (unsigned long)r.exc_pc, (unsigned long)(r.exc_pc - 1), (unsigned long)r.cycles);
        ok = ok && err == SIMD_E_FAULT && r.cause == EXC_ABORT && r.exc_pc >= 2 && r.exc_pc <= 21 &&
             !(mm_rd(MM_PROG_STATUS) & MM_PS_RUNNING);
        result("TEST 4h ABORT during a long program", ok);
    }

    /* ---------------------------------------------------------- TEST 5 */
    {
        job_t b[NJ];
        uint32_t p[2 + NJ];
        int n = 0;
        XTime t_reg, t_prog;
        uint32_t irq_reg, irq_prog;

        ok = 1;
        p[n++] = I_CFG(16, 16, 16);
        for (int j = 0; j < NJ; j++) {
            job_t x = { 16, 16, 16, 0, 1, 32 * j, 32 * j, 32 * j };
            b[j] = x;
            job_make(j, &b[j], 6000);
            ok = ok && job_load(j, &b[j]);
            p[n++] = job_instr(&b[j]);
        }
        p[n++] = I_END();

        /* (a) register mode: one START + one interrupt per multiply */
        simd_get_stats(&s0);
        XTime_GetTime(&t0);
        for (int j = 0; j < NJ && ok; j++) {
            simd_mmul_t op = { 16, 16, 16, (uint32_t)b[j].a_row, (uint32_t)b[j].b_row,
                               (uint32_t)b[j].c_row, MM_OPT_Q15 };
            ok = check(simd_mmul(&op), "register mmul");
        }
        XTime_GetTime(&t1);
        t_reg = t1 - t0;
        simd_get_stats(&s1);
        irq_reg = s1.irq_done - s0.irq_done;
        for (int j = 0; j < NJ; j++) ok = job_check(j, &b[j]) && ok;

        /* (b) one program */
        ok = ok && check(simd_prog_load(p, n), "prog load");
        memset(JC, 0, sizeof(JC));
        simd_get_stats(&s0);
        XTime_GetTime(&t0);
        ok = ok && check(simd_prog_run(TMO), "prog run");
        XTime_GetTime(&t1);
        t_prog = t1 - t0;
        simd_get_stats(&s1);
        irq_prog = (s1.irq_prog - s0.irq_prog) + (s1.irq_done - s0.irq_done);
        for (int j = 0; j < NJ; j++) ok = job_check(j, &b[j]) && ok;

        printf("  %d x 16x16x16: register mode %.2f us (%lu interrupts), program %.2f us (%lu interrupt)\r\n",
               NJ, us(t_reg), (unsigned long)irq_reg, us(t_prog), (unsigned long)irq_prog);
        result("TEST 5  8 multiplies: program == register mode", ok && irq_reg == NJ && irq_prog == 1);
    }

    /* ---------------------------------------------------------- TEST 6 */
    {
        const job_t b = { 16, 16, 16, 0, 1, 0, 0, 0 };
        const simd_mmul_t op = { 16, 16, 16, 0, 0, 0, MM_OPT_Q15 };
        job_make(0, &b, 6000);
        ok = job_load(0, &b) && check(simd_mmul(&op), "register mmul") && job_check(0, &b);
        result("TEST 6  register mode after programs", ok);
    }

    /* ================================================================ v2.4: MOV */
    if (!mov_supported()) {
        printf("\r\n(v2.2 bitstream: MOV / PROG_ENTRY tests skipped - program the v2.4 bitstream)\r\n");
    } else {
        /* ------------------------------------------------------ TEST 7 */
        /* C1 = A*B, then C2 = A*C1: C1 must reach Matrix B.
         * (a) v2.2 way: unload C1 to DDR, load it into B, second START
         * (b) v2.4 way: one program, MOV C->B inside the PL            */
        const job_t b = { 16, 16, 16, 0, 1, 0, 0, 0 };
        const simd_mmul_t op1 = { 16, 16, 16, 0, 0,   0, MM_OPT_Q15 };
        const simd_mmul_t op2 = { 16, 16, 16, 0, 256, 64, MM_OPT_Q15 };
        uint32_t p[] = { I_CFG(16, 16, 16),
                         I_MMUL(F_Q15, 0, 0, 0),             /* C[0]   = A * B    */
                         I_MOV(MEM_B, 256, MEM_C, 0, 32),    /* B[256] <- C[0..31] */
                         I_MMUL(F_Q15, 64, 0, 256),          /* C[64]  = A * C1   */
                         I_END() };
        XTime t_reg, t_prog;
        job_make(0, &b, 6000);                               /* JR[0] = C1        */
        mul_ref(JA[0], JR[0], JR[1], 16, 16, 16);            /* JR[1] = A * C1    */
        ok = job_load(0, &b);

        XTime_GetTime(&t0);
        ok = ok && check(simd_mmul(&op1), "mmul 1") &&
             check(simd_unload(JC[2], 32, 0), "unload C1") &&
             check(simd_load(SIMD_MAT_B, JC[2], 32, 256), "load C1 into B") &&
             check(simd_mmul(&op2), "mmul 2");
        XTime_GetTime(&t1);
        t_reg = t1 - t0;
        ok = ok && rows_equal("register mode C2", 64, 32, JR[1]);

        ok = ok && check(simd_prog_load(p, 5), "prog load") && clear_c(0, 128);
        XTime_GetTime(&t0);
        ok = ok && check(simd_prog_run(TMO), "prog run");
        XTime_GetTime(&t1);
        t_prog = t1 - t0;
        simd_prog_result(&r);
        ok = ok && rows_equal("program C1", 0, 32, JR[0]) && rows_equal("program C2", 64, 32, JR[1]);
        printf("  C2 = A*(A*B): register mode + DMA round trip %.2f us, program with MOV %.2f us (%lu cycles)\r\n",
               us(t_reg), us(t_prog), (unsigned long)r.cycles);
        result("TEST 7  MMUL -> MOV C->B -> MMUL, bit-exact", ok);

        /* ------------------------------------------------------ TEST 8 */
        {
            uint32_t q[] = { I_MOV(MEM_B,  64, MEM_A,   0, 16),     /* A -> B */
                             I_MOV(MEM_A,  96, MEM_B,  64, 16),     /* B -> A */
                             I_MOV(MEM_C, 160, MEM_A,  96, 16),     /* A -> C */
                             I_MOV(MEM_B, 128, MEM_C, 160, 16),     /* C -> B */
                             I_MOV(MEM_C, 208, MEM_B, 128, 16),     /* B -> C */
                             I_MOV(MEM_A, 304, MEM_C, 208, 16),     /* C -> A */
                             I_MOV(MEM_C, 320, MEM_A, 304, 16),     /* A -> C */
                             I_END() };
            for (int i = 0; i < 128; i++) JA[3][i] = rnd16(32000);
            ok = clear_c(160, 176) &&
                 check(simd_load(SIMD_MAT_A, JA[3], 16, 0), "load A") &&
                 check(simd_prog_load(q, 8), "prog load") && check(simd_prog_run(TMO), "prog run");
            simd_prog_result(&r);
            ok = ok && rows_equal("A->B->A->C", 160, 16, JA[3]) &&
                       rows_equal("..->C->B->C", 208, 16, JA[3]) &&
                       rows_equal("..->C->A->C", 320, 16, JA[3]);
            printf("  7 MOVs of 16 rows: %lu cycles\r\n", (unsigned long)r.cycles);
            result("TEST 8  MOV in all six directions", ok);
        }

        /* ------------------------------------------------------ TEST 9 */
        {
            uint32_t p_same[] = { I_CFG(8, 8, 8), I_MOV(MEM_C, 64, MEM_C, 0, 8), I_END() };
            uint32_t p_scal[] = { I_CFG(8, 8, 8),
                                  SIMD_ENC(OP_MOV, 0, SIMD_OPND(MEM_S, 0), SIMD_OPND(MEM_C, 0), 1), I_END() };
            uint32_t p_zero[] = { I_CFG(8, 8, 8), I_MOV(MEM_B, 0, MEM_C, 0, 0), I_END() };
            uint32_t p_end[]  = { I_CFG(8, 8, 8), I_MOV(MEM_B, 480, MEM_C, 0, 64), I_END() };
            expect_fault("TEST 9a MOV C -> C -> OPERAND @1",         p_same, 3, EXC_OPERAND, 1);
            expect_fault("TEST 9b MOV to scalar memory -> OPERAND",  p_scal, 3, EXC_OPERAND, 1);
            expect_fault("TEST 9c MOV of 0 rows -> SIZE @1",         p_zero, 3, EXC_SIZE,    1);
            expect_fault("TEST 9d MOV past the end -> SIZE @1",      p_end,  3, EXC_SIZE,    1);
        }

        /* ------------------------------------------------------ TEST 10 */
        {
            uint32_t prog0[]  = { I_CFG(8, 8, 8), I_END() };
            uint32_t prog20[] = { I_MOV(MEM_C, 400, MEM_A, 0, 16), I_END() };   /* A[0] = TEST 8 data */
            ok = clear_c(400, 16) &&
                 check(simd_prog_load_at(0, prog0, 2), "load at 0") &&
                 check(simd_prog_load_at(20, prog20, 2), "load at 20") &&
                 check(simd_prog_run_at(20, TMO), "run at 20");
            simd_prog_result(&r);
            ok = ok && r.pc == 21 && rows_equal("program at 20", 400, 16, JA[3]);
            ok = ok && check(simd_prog_run_at(0, TMO), "run at 0");
            simd_prog_result(&r);
            ok = ok && r.pc == 1;
            result("TEST 10 two resident programs, PROG_ENTRY", ok);
        }
    }

    simd_get_stats(&s1);
    printf("\r\nprograms %lu (faulted %lu), register multiplies %lu, saturated %lu\r\n",
           (unsigned long)s1.prog_count, (unsigned long)s1.prog_faults,
           (unsigned long)s1.mmul_count, (unsigned long)s1.sat_count);
    printf("===== %d passed, %d failed =====\r\n", pass_count, fail_count);
    return 0;
}
