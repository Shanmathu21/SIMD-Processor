/* ==========================================================================
 * test_irq.c - v2.1 board test: the accelerator driven by INTERRUPTS
 *
 * Software only, runs on the v2 bitstream. Vitis 2020.1: empty application,
 * src/ = test_irq.c + simd_drv.c + simd_drv.h + mm_accel.h (no other main()).
 * Build with -O2. UART 115200 baud.
 *
 *   TEST 1  8x8 integer, B = identity -> C must equal A
 *   TEST 2  64x64x64 Q15 against the ARM result (bit-exact)
 *   TEST 3  bad size (M = 12)  -> refused, reported through the interrupt
 *   TEST 4  interrupt latency: START -> event seen, versus CYCLES
 *   TEST 5  ARM works while the hardware computes: 8 jobs of 64x64x64,
 *           ARM prepares job j+1 while the accelerator computes job j,
 *           compared with doing the two one after the other
 *   at the end: interrupt counts per source must match the work done
 * ========================================================================== */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "xil_cache.h"
#include "xtime_l.h"
#include "simd_drv.h"

#define S      64
#define ROWS   (S * S / MM_LANES)          /* 512 BRAM rows = one 64x64 matrix */
#define JOBS   8
#define TMO    100000u                      /* us */

static int16_t A[2][S * S]       __attribute__((aligned(64)));
static int16_t B[2][S * S]       __attribute__((aligned(64)));
static int16_t C[S * S]          __attribute__((aligned(64)));
static int16_t Cseq[JOBS][S * S] __attribute__((aligned(64)));
static int16_t Covl[JOBS][S * S] __attribute__((aligned(64)));
static int16_t R[S * S];

static int pass_count, fail_count;

static double us(XTime t) { return 1e6 * (double)t / COUNTS_PER_SECOND; }
static int16_t sat16(int64_t x) { return x > 32767 ? 32767 : (x < -32768 ? -32768 : (int16_t)x); }

static void result(const char *name, int ok)
{
    printf("%-44s %s\r\n", name, ok ? "PASS" : "FAIL");
    if (ok) pass_count++; else fail_count++;
}

static int check(int err, const char *what)
{
    if (err) printf("  %s: %s\r\n", what, simd_strerror(err));
    return err == SIMD_OK;
}

/* Q15 reference, same rounding and saturation as write_back */
static void matmul_arm(const int16_t *a, const int16_t *b, int16_t *c, int n)
{
    for (int i = 0; i < n; i++)
        for (int j = 0; j < n; j++) {
            int64_t acc = 0;
            for (int k = 0; k < n; k++) acc += (int32_t)a[i * n + k] * b[k * n + j];
            c[i * n + j] = sat16((acc + 16384) >> 15);
        }
}

/* "prepare a job": the ARM work that overlaps with the hardware in TEST 5 */
static void make_job(int16_t *a, int16_t *b, int seed)
{
    for (int i = 0; i < S * S; i++) {
        a[i] = (int16_t)((((i + 101 * seed) * 41) % 7001) - 3500);
        b[i] = (int16_t)((((i + 77 * seed) * 29) % 7001) - 3500);
    }
}

static const simd_mmul_t MM64 = { S, S, S, 0, 0, 0, MM_OPT_Q15 };

int main(void)
{
    int err, ok;
    XTime t0, t1, t_seq, t_ovl;
    simd_stats_t s0, s1;

    printf("\r\n===== v2.1: accelerator driven by interrupts =====\r\n");
    err = simd_init();
    if (err) { printf("simd_init: %s\r\n", simd_strerror(err)); return 1; }
    simd_print_irq_ids();
    printf("PL clock %lu MHz\r\n\r\n", (unsigned long)mm_clk_mhz());
    simd_get_stats(&s0);

    /* ---------------------------------------------------------- TEST 1 */
    {
        static int16_t a8[64] __attribute__((aligned(64)));
        static int16_t b8[64] __attribute__((aligned(64)));
        static int16_t c8[64] __attribute__((aligned(64)));
        simd_mmul_t op = { 8, 8, 8, 0, 0, 0, 0 };          /* integer mode */
        for (int i = 0; i < 64; i++) { a8[i] = (int16_t)(i + 1); b8[i] = (i / 8 == i % 8); }
        ok = check(simd_load_start(SIMD_MAT_A, a8, 8, 0), "load A") &&
             check(simd_load_start(SIMD_MAT_B, b8, 8, 0), "load B") &&
             check(simd_wait(SIMD_EV_LOAD, TMO), "wait load") &&
             check(simd_mmul(&op), "mmul") &&
             check(simd_unload(c8, 8, 0), "unload");
        ok = ok && memcmp(c8, a8, sizeof(a8)) == 0;
        result("TEST 1  8x8 integer, C = A * I", ok);
    }

    /* ---------------------------------------------------------- TEST 2 */
    make_job(A[0], B[0], 0);
    matmul_arm(A[0], B[0], R, S);
    ok = check(simd_load_start(SIMD_MAT_A, A[0], ROWS, 0), "load A") &&
         check(simd_load_start(SIMD_MAT_B, B[0], ROWS, 0), "load B") &&
         check(simd_wait(SIMD_EV_LOAD, TMO), "wait load") &&
         check(simd_mmul(&MM64), "mmul") &&
         check(simd_unload(C, ROWS, 0), "unload");
    ok = ok && memcmp(C, R, sizeof(R)) == 0;
    result("TEST 2  64x64x64 Q15 == ARM (bit-exact)", ok);

    /* ---------------------------------------------------------- TEST 3 */
    {
        simd_mmul_t bad = MM64;
        uint32_t before;
        simd_get_stats(&s1);
        before = s1.irq_done;
        bad.m = 12;
        err = simd_mmul(&bad);
        simd_get_stats(&s1);
        result("TEST 3  bad size refused via interrupt",
               err == SIMD_E_SIZE && s1.irq_done == before + 1);
    }

    /* ---------------------------------------------------------- TEST 4 */
    {
        simd_stats_t s;
        XTime_GetTime(&t0);
        err = simd_mmul(&MM64);
        XTime_GetTime(&t1);
        simd_get_stats(&s);
        ok = err == SIMD_OK;
        if (ok) {
            double hw = (double)s.last_cycles / mm_clk_mhz();
            printf("  64x64x64: %lu cycles = %.2f us in the PE array, START -> event seen %.2f us,\r\n"
                   "  driver + interrupt overhead %.2f us\r\n",
                   (unsigned long)s.last_cycles, hw, us(t1 - t0), us(t1 - t0) - hw);
        }
        result("TEST 4  interrupt latency measured", ok);
    }

    /* ---------------------------------------------------------- TEST 5 */
    /* (a) one after the other: prepare, load, compute, unload */
    ok = 1;
    XTime_GetTime(&t0);
    for (int j = 0; j < JOBS && ok; j++) {
        make_job(A[0], B[0], j);
        ok = check(simd_load_start(SIMD_MAT_A, A[0], ROWS, 0), "load A") &&
             check(simd_load_start(SIMD_MAT_B, B[0], ROWS, 0), "load B") &&
             check(simd_wait(SIMD_EV_LOAD, TMO), "wait load") &&
             check(simd_mmul(&MM64), "mmul") &&
             check(simd_unload(Cseq[j], ROWS, 0), "unload");
    }
    XTime_GetTime(&t1);
    t_seq = t1 - t0;

    /* (b) overlapped: the ARM prepares job j+1 in the other DDR buffer while
     *     the accelerator computes job j (BRAM holds job j, so no conflict) */
    XTime_GetTime(&t0);
    make_job(A[0], B[0], 0);
    for (int j = 0; j < JOBS && ok; j++) {
        int p = j & 1;
        ok = check(simd_load_start(SIMD_MAT_A, A[p], ROWS, 0), "load A") &&
             check(simd_load_start(SIMD_MAT_B, B[p], ROWS, 0), "load B") &&
             check(simd_wait(SIMD_EV_LOAD, TMO), "wait load") &&
             check(simd_mmul_start(&MM64), "mmul start");
        if (!ok) break;
        if (j + 1 < JOBS) make_job(A[p ^ 1], B[p ^ 1], j + 1);   /* ARM works meanwhile */
        ok = check(simd_wait(SIMD_EV_DONE, TMO), "wait mmul") &&
             check(simd_unload(Covl[j], ROWS, 0), "unload");
    }
    XTime_GetTime(&t1);
    t_ovl = t1 - t0;

    ok = ok && memcmp(Cseq, Covl, sizeof(Cseq)) == 0;
    printf("  %d jobs, one after the other : %8.1f us (%6.1f us/job)\r\n", JOBS, us(t_seq), us(t_seq) / JOBS);
    printf("  %d jobs, ARM overlapped      : %8.1f us (%6.1f us/job)  speed-up %.2fx\r\n",
           JOBS, us(t_ovl), us(t_ovl) / JOBS, t_ovl ? (double)t_seq / t_ovl : 0.0);
    result("TEST 5  overlap gives identical results", ok);

    /* ---------------------------------------------------------- interrupt bookkeeping */
    simd_get_stats(&s1);
    {
        /* expected: T1 1+1+1+1, T2 1+1+1+1, T3 done only, T4 done only, T5 2*JOBS of each */
        uint32_t d  = s1.irq_done   - s0.irq_done;
        uint32_t la = s1.irq_load_a - s0.irq_load_a;
        uint32_t lb = s1.irq_load_b - s0.irq_load_b;
        uint32_t ul = s1.irq_unload - s0.irq_unload;
        uint32_t e_d = 4 + 2 * JOBS, e_l = 2 + 2 * JOBS;
        printf("\r\ninterrupts: done %lu (expect %lu), load A %lu, load B %lu, unload %lu (expect %lu each)\r\n",
               (unsigned long)d, (unsigned long)e_d, (unsigned long)la, (unsigned long)lb,
               (unsigned long)ul, (unsigned long)e_l);
        printf("multiplies %lu, PE cycles %llu, saturated %lu\r\n",
               (unsigned long)s1.mmul_count, (unsigned long long)s1.pe_cycles, (unsigned long)s1.sat_count);
        result("interrupt counts match the work done",
               d == e_d && la == e_l && lb == e_l && ul == e_l);
    }

    printf("\r\n===== %d passed, %d failed =====\r\n", pass_count, fail_count);
    return 0;
}
