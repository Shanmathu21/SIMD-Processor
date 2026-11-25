/* ==========================================================================
 * lms_prog.c - Block-LMS on the accelerator: v2 flow vs v2.4 program flow
 *              vs v2.7 stream (all blocks from one RUN)
 *              vs v2.8 stream (Xaug built on chip with VSHIFT)
 *
 * Needs the v2.4 bitstream; flow (c) needs v2.7 (skipped otherwise). Vitis: put THIS file, lms_data.h (from
 * gen_lms_data.py), ../simd_drv.c, ../simd_drv.h, ../simd_isa.h and
 * ../mm_accel.h in the application's src/ (no other main()). -O2, UART 115200.
 *
 * The maths is the same as lms_test.c (P taps, block L, sub-blocks of LS):
 *   step 1   r = Xaug^T [w ; -1] = y - d     MMUL, TA      (LS x 8)
 *   step 2   g = X r                          MMUL          (P x 8)
 *   step 3   w = [I/2 I/2 -mu*I ..] [w ; w ; g ..]          (P x 8)
 *
 * (a) v2 flow     : the ARM starts every multiply and moves r, g and w
 *                   C BRAM -> DDR -> B BRAM with the DMAs (4 + 5S transfers)
 * (b) v2.4 flow   : the whole block is a PROGRAM; MOV copies r, g and w
 *                   from Matrix C to Matrix B inside the PL. Per block the
 *                   ARM only loads Xaug (S transfers) and reads r and w for
 *                   monitoring / checking (S + 1 transfers).
 * (c) v2.7 stream : ONE program for all NB blocks (LOOP). Each sub-block
 *                   WAITs until its Xaug has arrived (DMA event 6), uses
 *                   Matrix A rows 0 or 256 (ping/pong), and SIGNALs when
 *                   it no longer needs that half. Meanwhile the ARM builds
 *                   and loads the next Xaug into the other half. Per block
 *                   the ARM only loads Xaug; w is read once at the end.
 * (d) v2.8 stream : as (c), but the ARM sends only the new samples (d and
 *                   the x window, 2*LS + P values instead of (P+8)*LS) and
 *                   the program builds Xaug in Matrix A with VSHIFT.
 *
 * Program for one sub-block s (entry address ENTRY(s)):
 *     CFG  LS, 8, KX
 *     MMUL Q15|TA  C[C1] = A[XA] * B[W1]          r
 *     MOV  B[R]          <- C[C1], LS rows
 *     CFG  P, 8, LS
 *     MMUL Q15     C[C2] = A[XA] * B[R]           g
 *     MOV  B[U+(2+s)P]   <- C[C2], P rows
 *     END                                          (not after the last s:
 *   the last sub-block continues with the update)
 *     CFG  P, 8, K3
 *     MMUL Q15     C[C3] = A[A3] * B[U]           new w
 *     MOV  B[W1] <- C[C3];  MOV B[U] <- C[C3];  MOV B[U+P] <- C[C3]
 *     END
 *
 * Both flows are checked bit-exact against the ARM reference after every
 * block, and the final weights against the Python model (lms_w_expect).
 * ========================================================================== */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "xil_cache.h"
#include "xtime_l.h"
#include "simd_drv.h"
#include "simd_isa.h"
#include "lms_data.h"

/* ------------------------------------------------------------ sizes */
#define P      LMS_P
#define L      LMS_L
#define LS     LMS_SUB
#define S      (L / LS)
#define NB     LMS_BLOCKS
#define MUQ    LMS_MU_Q15
#define KX     (P + 8)                 /* rows of Xaug = K of step 1 */
#define K3     ((2 + S) * P)           /* K of step 3                */
#define ROWS(n_values) ((n_values) / 8)

/* ------------------------------------------------------------ BRAM map (same as lms_test.c) */
#define XA_BASE   0
#define A3_BASE   (MM_BRAM_ROWS - ROWS(P * K3))
#define W1_BASE   0
#define K1_BASE   (P)
#define R_BASE    (P + 8)
#define U_BASE    (R_BASE + LS)
#define C1_BASE   0
#define C2_BASE   256
#define C3_BASE   384

#if (P % 8) || (L % 8) || (LS % 8) || (L % LS)
#error "LMS_P, LMS_L, LMS_SUB must be multiples of 8 and LMS_SUB must divide LMS_L"
#endif
#if (LS > 248) || (KX > 248) || (K3 > 248)
#error "a matrix dimension exceeds 248 - use a smaller LMS_SUB or fewer taps"
#endif
#if (ROWS(KX * LS) > A3_BASE) || (U_BASE + K3 > MM_BRAM_ROWS) || (LS > C2_BASE) || (P > 128)
#error "LMS sizes do not fit in the BRAMs - regenerate lms_data.h with gen_lms_data.py"
#endif
#if (A3_BASE % 8) || (U_BASE % 8)
#error "program mode needs every base row on a multiple of 8"
#endif
#define PROG_WORDS (7 * S + 5)
#if PROG_WORDS > 64
#error "too many sub-blocks for the 64-word instruction memory - use a longer LMS_SUB"
#endif

#define TMO 200000u                    /* us */

/* (c) stream: Xaug ping at A row 0, pong at A row 256 */
#define XA_PONG       256
#define STREAM_WORDS  (8 * S + 7)
#define WAIT_TMO      12207u          /* x 1024 clocks = ~100 ms at 125 MHz */

/* ------------------------------------------------------------ DDR buffers */
static int16_t xaug_buf[KX * LS] __attribute__((aligned(64)));
static int16_t a3_buf[P * K3]    __attribute__((aligned(64)));
static int16_t k1_buf[8 * 8]     __attribute__((aligned(64)));
static int16_t w_buf[P * 8]      __attribute__((aligned(64)));
static int16_t r_buf[LS * 8]     __attribute__((aligned(64)));
static int16_t g_buf[P * 8]      __attribute__((aligned(64)));

/* ------------------------------------------------------------ reference */
static int16_t ref_w[P], ref_r[LS], ref_g[P];
static int16_t ref_hist[NB][P];        /* w after every block */
static double  ref_mse[NB];

static uint32_t prog[64];                  /* the whole instruction memory: fits (b), (c), (d) */
static int      entry[S];
static uint32_t prog_cycles;

/* ============================================================ helpers */
static inline int16_t q15_round(int64_t acc)
{
    acc = (acc + 16384) >> 15;
    return acc > 32767 ? 32767 : (acc < -32768 ? -32768 : (int16_t)acc);
}

static double us(XTime t) { return 1e6 * (double)t / COUNTS_PER_SECOND; }

static void fail(const char *what, int err)
{
    simd_prog_result_t r;
    simd_prog_result(&r);
    printf("\r\nERROR: %s: %s\r\n", what, simd_strerror(err));
    if (err == SIMD_E_FAULT)
        printf("  program fault: %s at pc %lu\r\n", simd_exc_name(r.cause), (unsigned long)r.exc_pc);
    while (1) ;
}
#define CHK(call, what) do { int e_ = (call); if (e_) fail(what, e_); } while (0)

/* Xaug (KX x LS): rows 0..P-1 = X (X[k][j] = x[n0+j-k]), row P = d, rows P+1.. = 0 */
static void build_xaug(int b, int s)
{
    int n0 = P - 1 + b * L + s * LS;
    for (int k = 0; k < P; k++)
        memcpy(&xaug_buf[k * LS], &lms_x[n0 - k], LS * sizeof(int16_t));
    memcpy(&xaug_buf[P * LS], &lms_d[n0], LS * sizeof(int16_t));
    memset(&xaug_buf[(P + 1) * LS], 0, 7 * LS * sizeof(int16_t));
}

static double err_power(void)          /* r = -e, column 0 of r_buf */
{
    double sum = 0.0;
    for (int j = 0; j < LS; j++) { double e = r_buf[j * 8] / 32768.0; sum += e * e; }
    return sum;
}

static int w_matches(int b)
{
    for (int k = 0; k < P; k++) if (w_buf[k * 8] != ref_hist[b][k]) return 0;
    return 1;
}

/* 10*log10(v) without libm */
static double db(double v)
{
    int e2 = 0;
    double z, z2, ln_m;
    if (v <= 1e-20) return -200.0;
    while (v >= 2.0) { v *= 0.5; e2++; }
    while (v < 1.0)  { v *= 2.0; e2--; }
    z = (v - 1.0) / (v + 1.0);  z2 = z * z;
    ln_m = 2.0 * z * (1.0 + z2 / 3 + z2 * z2 / 5 + z2 * z2 * z2 / 7 + z2 * z2 * z2 * z2 / 9);
    return 10.0 * (ln_m + e2 * 0.69314718055994531) / 2.30258509299404568;
}

/* ============================================================ ARM reference (all blocks) */
static void ref_run(void)
{
    static int64_t g_sum[P];
    memset(ref_w, 0, sizeof(ref_w));
    for (int b = 0; b < NB; b++) {
        double err = 0.0;
        for (int i = 0; i < P; i++) g_sum[i] = 0;
        for (int s = 0; s < S; s++) {
            int n0 = P - 1 + b * L + s * LS;
            for (int j = 0; j < LS; j++) {
                int64_t acc = -32768LL * lms_d[n0 + j];
                for (int k = 0; k < P; k++) acc += (int32_t)lms_x[n0 + j - k] * ref_w[k];
                ref_r[j] = q15_round(acc);
                err += (ref_r[j] / 32768.0) * (ref_r[j] / 32768.0);
            }
            for (int k = 0; k < P; k++) {
                int64_t acc = 0;
                for (int j = 0; j < LS; j++) acc += (int32_t)lms_x[n0 + j - k] * ref_r[j];
                ref_g[k] = q15_round(acc);
                g_sum[k] += ref_g[k];
            }
        }
        for (int k = 0; k < P; k++)
            ref_w[k] = q15_round(32768LL * ref_w[k] - (int64_t)MUQ * g_sum[k]);
        memcpy(ref_hist[b], ref_w, sizeof(ref_w));
        ref_mse[b] = err / L;
    }
}

/* ============================================================ shared set-up: w = 0, constants */
static void hw_reset_state(void)
{
    memset(k1_buf, 0, sizeof(k1_buf));
    k1_buf[0] = -32768;                                   /* row 0 = [-1, 0 ...] */
    memset(a3_buf, 0, sizeof(a3_buf));
    for (int i = 0; i < P; i++) {
        a3_buf[i * K3 + i]     = 16384;                   /* I/2 */
        a3_buf[i * K3 + P + i] = 16384;                   /* I/2 */
        for (int s = 0; s < S; s++) a3_buf[i * K3 + (2 + s) * P + i] = (int16_t)(-MUQ);
    }
    memset(w_buf, 0, sizeof(w_buf));
    CHK(simd_load(SIMD_MAT_A, a3_buf, ROWS(P * K3), A3_BASE), "load A3");
    CHK(simd_load(SIMD_MAT_B, k1_buf, 8, K1_BASE), "load K1");
    CHK(simd_load(SIMD_MAT_B, w_buf, P, W1_BASE), "load w");
    CHK(simd_load(SIMD_MAT_B, w_buf, P, U_BASE), "load w");
    CHK(simd_load(SIMD_MAT_B, w_buf, P, U_BASE + P), "load w");
}

/* ============================================================ (a) v2 flow: ARM drives every step */
static double block_v2(int b)
{
    double err = 0.0;
    simd_mmul_t st1 = { LS, 8, KX, XA_BASE, W1_BASE, C1_BASE, MM_OPT_Q15 | MM_OPT_TA };
    simd_mmul_t st2 = { P,  8, LS, XA_BASE, R_BASE,  C2_BASE, MM_OPT_Q15 };
    simd_mmul_t st3 = { P,  8, K3, A3_BASE, U_BASE,  C3_BASE, MM_OPT_Q15 };

    CHK(simd_load(SIMD_MAT_B, w_buf, P, W1_BASE), "w -> B");
    CHK(simd_load(SIMD_MAT_B, w_buf, P, U_BASE), "w -> B");
    CHK(simd_load(SIMD_MAT_B, w_buf, P, U_BASE + P), "w -> B");
    for (int s = 0; s < S; s++) {
        build_xaug(b, s);
        CHK(simd_load(SIMD_MAT_A, xaug_buf, ROWS(KX * LS), XA_BASE), "Xaug -> A");
        CHK(simd_mmul(&st1), "step 1");
        CHK(simd_unload(r_buf, LS, C1_BASE), "r -> DDR");
        CHK(simd_load(SIMD_MAT_B, r_buf, LS, R_BASE), "r -> B");
        CHK(simd_mmul(&st2), "step 2");
        CHK(simd_unload(g_buf, P, C2_BASE), "g -> DDR");
        CHK(simd_load(SIMD_MAT_B, g_buf, P, U_BASE + (2 + s) * P), "g -> B");
        err += err_power();
    }
    CHK(simd_mmul(&st3), "step 3");
    CHK(simd_unload(w_buf, P, C3_BASE), "w -> DDR");
    return err / L;
}

/* ============================================================ (b) v2.4 flow: one program per block */
static int build_program(void)
{
    int n = 0;
    for (int s = 0; s < S; s++) {
        entry[s] = n;
        prog[n++] = I_CFG(LS, 8, KX);
        prog[n++] = I_MMUL(F_Q15 | F_TA, C1_BASE, XA_BASE, W1_BASE);
        prog[n++] = I_MOV(MEM_B, R_BASE, MEM_C, C1_BASE, LS);
        prog[n++] = I_CFG(P, 8, LS);
        prog[n++] = I_MMUL(F_Q15, C2_BASE, XA_BASE, R_BASE);
        prog[n++] = I_MOV(MEM_B, U_BASE + (2 + s) * P, MEM_C, C2_BASE, P);
        if (s != S - 1) prog[n++] = I_END();
    }
    prog[n++] = I_CFG(P, 8, K3);                          /* update, after the last sub-block */
    prog[n++] = I_MMUL(F_Q15, C3_BASE, A3_BASE, U_BASE);
    prog[n++] = I_MOV(MEM_B, W1_BASE,    MEM_C, C3_BASE, P);
    prog[n++] = I_MOV(MEM_B, U_BASE,     MEM_C, C3_BASE, P);
    prog[n++] = I_MOV(MEM_B, U_BASE + P, MEM_C, C3_BASE, P);
    prog[n++] = I_END();
    return n;
}

static double mse_v24[NB];                     /* filled in the timed loop, printed after */
static char   same_v24[NB];

static double block_v24(int b)
{
    double err = 0.0;
    simd_prog_result_t r;
    for (int s = 0; s < S; s++) {
        build_xaug(b, s);
        CHK(simd_load(SIMD_MAT_A, xaug_buf, ROWS(KX * LS), XA_BASE), "Xaug -> A");
        CHK(simd_prog_run_at(entry[s], TMO), "program");
        simd_prog_result(&r);
        prog_cycles += r.cycles;
        CHK(simd_unload(r_buf, LS, C1_BASE), "r -> DDR (monitoring)");
        err += err_power();
    }
    CHK(simd_unload(w_buf, P, C3_BASE), "w -> DDR (checking)");
    return err / L;
}


/* ============================================================ (c) v2.7 stream: one RUN, all blocks */
static const char *stream_problem(void)
{
    if (simd_hw_minor() < 7)                      return "needs the v2.7 bitstream";
    if (ROWS(KX * LS) > XA_PONG)                  return "Xaug larger than half of Matrix A";
    if (XA_PONG + ROWS(KX * LS) > A3_BASE)        return "Xaug pong half overlaps the step-3 constants";
    if (NB > 255)                                 return "more than 255 blocks (LOOP count)";
    if (STREAM_WORDS > 64)                        return "program longer than 64 words (too many sub-blocks)";
    return 0;
}

/* LOOP NB { per sub-block s: WAIT Xaug; r; MOV; g; SIGNAL; MOV } + update, END.
 * Chunk k = b*S + s uses A half k & 1: half (s & 1) is in the instruction, and
 * if S is odd the PP flag (mask A) flips it on every second block.             */
static int build_stream_program(void)
{
    int n = 0, end;
    uint32_t pp = (S & 1) ? F_PP : 0;
    prog[n++] = 0;                                        /* LOOP, patched below */
    for (int s = 0; s < S; s++) {
        int xa = XA_BASE + (s & 1) * XA_PONG;
        prog[n++] = I_WAIT(EV_LOAD_A, WAIT_TMO);
        prog[n++] = I_CFG(LS, 8, KX);
        prog[n++] = I_MMUL(F_Q15 | F_TA | pp, C1_BASE, xa, W1_BASE);
        prog[n++] = I_MOV(MEM_B, R_BASE, MEM_C, C1_BASE, LS);
        prog[n++] = I_CFG(P, 8, LS);
        prog[n++] = I_MMUL(F_Q15 | pp, C2_BASE, xa, R_BASE);
        prog[n++] = I_SIGNAL(0);                          /* this A half is free */
        prog[n++] = I_MOV(MEM_B, U_BASE + (2 + s) * P, MEM_C, C2_BASE, P);
    }
    prog[n++] = I_CFG(P, 8, K3);
    prog[n++] = I_MMUL(F_Q15, C3_BASE, A3_BASE, U_BASE);
    prog[n++] = I_MOV(MEM_B, W1_BASE,    MEM_C, C3_BASE, P);
    prog[n++] = I_MOV(MEM_B, U_BASE,     MEM_C, C3_BASE, P);
    prog[n++] = I_MOV(MEM_B, U_BASE + P, MEM_C, C3_BASE, P);
    end = n - 1;
    prog[0] = I_LOOP(NB, end, PP_A);
    prog[n++] = I_END();
    return n;
}

/* returns the time for all NB blocks; w_buf = final w */
static XTime run_stream(uint32_t *cycles)
{
    XTime t0, t1;
    simd_prog_result_t r;
    int total = NB * S;

    CHK(simd_prog_load(prog, build_stream_program()), "stream program load");
    hw_reset_state();                                     /* A3, K1, w = 0 */
    simd_event_clear(0xFF);                               /* forget the set-up loads */

    XTime_GetTime(&t0);
    build_xaug(0, 0);
    CHK(simd_load(SIMD_MAT_A, xaug_buf, ROWS(KX * LS), XA_BASE), "Xaug 0");
    CHK(simd_prog_start(), "stream RUN");
    for (int k = 1; k < total; k++) {
        if (k >= 2) CHK(simd_wait_signal((uint32_t)(k - 1), TMO), "wait SIGNAL");  /* half k&1 free */
        build_xaug(k / S, k % S);
        CHK(simd_load(SIMD_MAT_A, xaug_buf, ROWS(KX * LS), (k & 1) * XA_PONG), "Xaug k");
    }
    CHK(simd_wait(SIMD_EV_PROG, TMO), "stream END");
    XTime_GetTime(&t1);
    simd_prog_result(&r);
    *cycles = r.cycles;
    CHK(simd_unload(w_buf, P, C3_BASE), "final w -> DDR");
    return t1 - t0;
}

/* ============================================================ (d) v2.8 stream: Xaug built on chip (VSHIFT) */
/* Per sub-block the ARM sends only the new samples, one staging buffer of
 * 2*LS + P values: [ d(n0 .. n0+LS-1) | x(n0-P .. n0+LS-1) ]  (17 rows for
 * P = 8, LS = 64) into Matrix B rows ST_BASE (ping) / ST_BASE + 256 (pong).
 * The program builds Xaug in Matrix A with VSHIFT:
 *     A[XA + P*LS/8 ..]  (d row of Xaug)   = staging values 0 .. LS-1
 *     A[XA + k*LS/8 ..]  (tap k, x(n0-k+j)) = staging values LS + P - k + j
 * The zero rows of Xaug are written once before the stream starts.        */
#define ST_VALUES   (2 * LS + P)
#define ST_ROWS     ROWS(ST_VALUES)
#define ST_BASE     (((U_BASE + K3) + 7) / 8 * 8)          /* first free slot in B */
#define ST_PONG     256
#define V28_WORDS   (1 + S * (P + 10) + 6)
static int16_t stage_buf[ST_VALUES] __attribute__((aligned(64)));

static const char *v28_problem(void)
{
    if (simd_hw_minor() < 8)                      return "needs the v2.8 bitstream (VSHIFT)";
    if (LS % 64)                                  return "LMS_SUB must be a multiple of 64 (VSHIFT block of LS values)";
    if (LS + P > 255)                             return "LMS_SUB + taps > 255 (VSHIFT shift range)";
    if (ST_BASE + ST_ROWS > ST_PONG)              return "staging buffer does not fit below row 256 of Matrix B";
    if (NB > 255)                                 return "more than 255 blocks (LOOP count)";
    if (V28_WORDS > 64)                           return "program longer than 64 words";
    return 0;
}

static void build_stage(int b, int s)
{
    int n0 = P - 1 + b * L + s * LS;
    memcpy(&stage_buf[0], &lms_d[n0], LS * sizeof(int16_t));
    for (int i = 0; i < P + LS; i++) {                     /* x(n0-P) is never used: may be x(-1) */
        int idx = n0 - P + i;
        stage_buf[LS + i] = idx < 0 ? 0 : lms_x[idx];
    }
}

/* LOOP NB { per sub-block s: WAIT staging; CFG; VSHIFT d; VSHIFT x P times; SIGNAL;
 *           r; MOV; g; MOV } + update, END.  Chunk k = b*S + s uses B half k & 1. */
static int build_v28_program(void)
{
    int n = 0, end;
    uint32_t pp = (S & 1) ? F_PP : 0;
    prog[n++] = 0;                                        /* LOOP, patched below */
    for (int s = 0; s < S; s++) {
        int st = ST_BASE + (s & 1) * ST_PONG;
        prog[n++] = I_WAIT(EV_LOAD_B, WAIT_TMO);
        prog[n++] = I_CFG(8, LS / 8, 8);                  /* VSHIFT block: LS values = LS/8 rows */
        prog[n++] = I_VSHIFT(MEM_A, XA_BASE + P * LS / 8, MEM_B, st, 0) | (pp << 24);
        for (int k = 0; k < P; k++)
            prog[n++] = I_VSHIFT(MEM_A, XA_BASE + k * LS / 8, MEM_B, st, LS + P - k) | (pp << 24);
        prog[n++] = I_SIGNAL(0);                          /* staging half is free again */
        prog[n++] = I_CFG(LS, 8, KX);
        prog[n++] = I_MMUL(F_Q15 | F_TA, C1_BASE, XA_BASE, W1_BASE);
        prog[n++] = I_MOV(MEM_B, R_BASE, MEM_C, C1_BASE, LS);
        prog[n++] = I_CFG(P, 8, LS);
        prog[n++] = I_MMUL(F_Q15, C2_BASE, XA_BASE, R_BASE);
        prog[n++] = I_MOV(MEM_B, U_BASE + (2 + s) * P, MEM_C, C2_BASE, P);
    }
    prog[n++] = I_CFG(P, 8, K3);
    prog[n++] = I_MMUL(F_Q15, C3_BASE, A3_BASE, U_BASE);
    prog[n++] = I_MOV(MEM_B, W1_BASE,    MEM_C, C3_BASE, P);
    prog[n++] = I_MOV(MEM_B, U_BASE,     MEM_C, C3_BASE, P);
    prog[n++] = I_MOV(MEM_B, U_BASE + P, MEM_C, C3_BASE, P);
    end = n - 1;
    prog[0] = I_LOOP(NB, end, PP_B);
    prog[n++] = I_END();
    return n;
}

/* returns the time for all NB blocks; w_buf = final w */
static XTime run_v28(uint32_t *cycles, int *words)
{
    XTime t0, t1;
    simd_prog_result_t r;
    int total = NB * S;

    *words = build_v28_program();
    CHK(simd_prog_load(prog, *words), "v2.8 program load");
    hw_reset_state();                                     /* A3, K1, w = 0 */
    memset(xaug_buf, 0, sizeof(xaug_buf));                /* zero rows of Xaug, once */
    CHK(simd_load(SIMD_MAT_A, xaug_buf, ROWS(KX * LS), XA_BASE), "Xaug zero rows");
    simd_event_clear(0xFF);                               /* forget the set-up loads */

    XTime_GetTime(&t0);
    build_stage(0, 0);
    CHK(simd_load(SIMD_MAT_B, stage_buf, ST_ROWS, ST_BASE), "stage 0");
    CHK(simd_prog_start(), "v2.8 RUN");
    for (int k = 1; k < total; k++) {
        if (k >= 2) CHK(simd_wait_signal((uint32_t)(k - 1), TMO), "wait SIGNAL");  /* half k&1 free */
        build_stage(k / S, k % S);
        CHK(simd_load(SIMD_MAT_B, stage_buf, ST_ROWS, ST_BASE + (k & 1) * ST_PONG), "stage k");
    }
    CHK(simd_wait(SIMD_EV_PROG, TMO), "v2.8 END");
    XTime_GetTime(&t1);
    simd_prog_result(&r);
    *cycles = r.cycles;
    CHK(simd_unload(w_buf, P, C3_BASE), "final w -> DDR");
    return t1 - t0;
}

/* ============================================================ main */
int main(void)
{
    XTime t0, t1, t_arm, t_v2, t_v24;
    int bad_v2 = 0, bad_v24 = 0, words, err;
    simd_stats_t s0, s1;
    uint32_t irq_v2, irq_v24;

    printf("\r\n===== Block-LMS: v2 flow vs v2.4 program (MOV) vs v2.7 stream vs v2.8 stream (VSHIFT) =====\r\n");
    printf("taps P=%d, block L=%d (%d sub-block(s) of %d), %d blocks, mu=%.6f\r\n",
           P, L, S, LS, NB, MUQ / 32768.0);
    err = simd_init();
    if (err) { printf("simd_init: %s\r\n", simd_strerror(err)); return 1; }
    if ((mm_rd(MM_HWCFG) & 0xFFu) < 4u) {
        printf("ERROR: needs the v2.4 bitstream (HWCFG = 0x%08lx)\r\n", (unsigned long)mm_rd(MM_HWCFG));
        return 1;
    }

    /* ---------------- ARM reference */
    XTime_GetTime(&t0);
    ref_run();
    XTime_GetTime(&t1);
    t_arm = t1 - t0;

    /* ---------------- (a) v2 flow */
    hw_reset_state();
    simd_get_stats(&s0);
    XTime_GetTime(&t0);
    for (int b = 0; b < NB; b++) {
        block_v2(b);
        if (!w_matches(b)) bad_v2++;
    }
    XTime_GetTime(&t1);
    t_v2 = t1 - t0;
    simd_get_stats(&s1);
    irq_v2 = (s1.irq_done - s0.irq_done) + (s1.irq_load_a - s0.irq_load_a) +
             (s1.irq_load_b - s0.irq_load_b) + (s1.irq_unload - s0.irq_unload);

    /* ---------------- (b) v2.4 program flow */
    words = build_program();
    CHK(simd_prog_load(prog, words), "program load");
    hw_reset_state();
    simd_get_stats(&s0);
    printf("\r\nprogram: %d words, entries", words);
    for (int s = 0; s < S; s++) printf(" %d", entry[s]);
    printf("\r\nblock   MSE (dB)   v2.4 == ARM\r\n");
    XTime_GetTime(&t0);
    for (int b = 0; b < NB; b++) {             /* no printf inside the timer: the UART is slow */
        mse_v24[b]  = block_v24(b);
        same_v24[b] = (char)w_matches(b);
    }
    XTime_GetTime(&t1);
    t_v24 = t1 - t0;
    simd_get_stats(&s1);
    for (int b = 0; b < NB; b++) {
        if (!same_v24[b]) bad_v24++;
        if (b < 3 || b % (NB / 10 ? NB / 10 : 1) == 0 || b == NB - 1 || !same_v24[b])
            printf("%5d   %8.1f   %s\r\n", b, db(mse_v24[b]), same_v24[b] ? "yes" : "NO");
    }
    irq_v24 = (s1.irq_prog - s0.irq_prog) + (s1.irq_load_a - s0.irq_load_a) +
              (s1.irq_load_b - s0.irq_load_b) + (s1.irq_unload - s0.irq_unload);

    /* ---------------- results */
    {
        int py_ok = 1;
        for (int k = 0; k < P; k++) if (w_buf[k * 8] != lms_w_expect[k]) py_ok = 0;
        printf("\r\ntap   w (v2.4 hw)   Python      true h\r\n");
        for (int k = 0; k < P; k++)
            printf("%3d   %10.5f   %9.5f   %9.5f\r\n", k, w_buf[k * 8] / 32768.0,
                   lms_w_expect[k] / 32768.0, LMS_HAVE_H ? lms_h[k] / 32768.0 : 0.0);
        printf("\r\nv2 flow   vs ARM   : %s (%d of %d blocks differ)\r\n", bad_v2 ? "FAIL" : "PASS", bad_v2, NB);
        printf("v2.4 flow vs ARM   : %s (%d of %d blocks differ)\r\n", bad_v24 ? "FAIL" : "PASS", bad_v24, NB);
        printf("v2.4 flow vs Python: %s\r\n", py_ok ? "PASS (bit-exact)" : "FAIL");
    }
    printf("\r\nper block          time      DMA transfers  interrupts\r\n");
    printf("ARM only        %8.2f us\r\n", us(t_arm) / NB);
    printf("v2 flow         %8.2f us   %6d        %6.1f\r\n", us(t_v2) / NB, 4 + 5 * S, (double)irq_v2 / NB);
    printf("v2.4 program    %8.2f us   %6d        %6.1f\r\n", us(t_v24) / NB, 2 * S + 1, (double)irq_v24 / NB);
    printf("program cycles per block: %lu (%.2f us at %lu MHz)\r\n",
           (unsigned long)(prog_cycles / NB), (double)prog_cycles / NB / mm_clk_mhz(),
           (unsigned long)mm_clk_mhz());
    printf("speed-up v2.4 vs v2 flow: %.2fx\r\n", t_v24 ? (double)t_v2 / t_v24 : 0.0);

    /* ---------------- (c) v2.7 stream */
    {
        const char *why = stream_problem();
        if (why) {
            printf("\r\nv2.7 stream skipped: %s\r\n", why);
        } else {
            uint32_t cyc, irq_s;
            int w_ok = 1, py_ok = 1;
            XTime t_s;
            simd_get_stats(&s0);
            t_s = run_stream(&cyc);
            simd_get_stats(&s1);
            irq_s = (s1.irq_prog - s0.irq_prog) + (s1.irq_sig - s0.irq_sig) +
                    (s1.irq_load_a - s0.irq_load_a) + (s1.irq_load_b - s0.irq_load_b) +
                    (s1.irq_unload - s0.irq_unload);
            for (int k = 0; k < P; k++) {
                if (w_buf[k * 8] != ref_hist[NB - 1][k]) w_ok = 0;
                if (w_buf[k * 8] != lms_w_expect[k])     py_ok = 0;
            }
            printf("\r\nv2.7 stream: %d blocks from ONE RUN, %lu SIGNALs\r\n",
                   NB, (unsigned long)simd_sig_count());
            printf("v2.7 stream vs ARM   : %s (final w after %d blocks)\r\n", w_ok ? "PASS" : "FAIL", NB);
            printf("v2.7 stream vs Python: %s\r\n", py_ok ? "PASS (bit-exact)" : "FAIL");
            printf("v2.7 stream    %8.2f us   %6d        %6.1f   (%lu PL cycles per block)\r\n",
                   us(t_s) / NB, S, (double)irq_s / NB, (unsigned long)(cyc / NB));
            printf("speed-up v2.7 vs v2 flow: %.2fx, vs ARM only: %.2fx\r\n",
                   t_s ? (double)t_v2 / t_s : 0.0, t_s ? (double)t_arm / t_s : 0.0);
        }
    }

    /* ---------------- (d) v2.8 stream, Xaug built on chip */
    {
        const char *why = v28_problem();
        if (why) {
            printf("\r\nv2.8 stream skipped: %s\r\n", why);
        } else {
            uint32_t cyc, irq_s;
            int w_ok = 1, py_ok = 1, words8;
            XTime t_s;
            simd_get_stats(&s0);
            t_s = run_v28(&cyc, &words8);
            simd_get_stats(&s1);
            irq_s = (s1.irq_prog - s0.irq_prog) + (s1.irq_sig - s0.irq_sig) +
                    (s1.irq_load_a - s0.irq_load_a) + (s1.irq_load_b - s0.irq_load_b) +
                    (s1.irq_unload - s0.irq_unload);
            for (int k = 0; k < P; k++) {
                if (w_buf[k * 8] != ref_hist[NB - 1][k]) w_ok = 0;
                if (w_buf[k * 8] != lms_w_expect[k])     py_ok = 0;
            }
            printf("\r\nv2.8 stream: %d blocks from ONE RUN, %d-word program, %lu SIGNALs\r\n",
                   NB, words8, (unsigned long)simd_sig_count());
            printf("  per sub-block the ARM sends %d values (%d bytes) instead of %d (%d bytes)\r\n",
                   ST_VALUES, 2 * ST_VALUES, KX * LS, 2 * KX * LS);
            printf("v2.8 stream vs ARM   : %s (final w after %d blocks)\r\n", w_ok ? "PASS" : "FAIL", NB);
            printf("v2.8 stream vs Python: %s\r\n", py_ok ? "PASS (bit-exact)" : "FAIL");
            printf("v2.8 stream    %8.2f us   %6d        %6.1f   (%lu PL cycles per block)\r\n",
                   us(t_s) / NB, S, (double)irq_s / NB, (unsigned long)(cyc / NB));
            printf("speed-up v2.8 vs v2 flow: %.2fx, vs ARM only: %.2fx\r\n",
                   t_s ? (double)t_v2 / t_s : 0.0, t_s ? (double)t_arm / t_s : 0.0);
        }
    }
    printf("===== done =====\r\n");
    return 0;
}
