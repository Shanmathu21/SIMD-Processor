/* ==========================================================================
 * bf_prog.c - adaptive beamforming on the accelerator: complex Block-LMS,
 *             8 antennas, up to 8 beams learned at the same time
 *
 * Needs the v2.8 bitstream (hw/mm_system_v28.xsa); flow (a) runs from v2.5,
 * flow (b) needs v2.7 or later. Vitis: put THIS file, bf_data.h (from
 * gen_bf_data.py), ../simd_drv.c, ../simd_drv.h, ../simd_isa.h and
 * ../mm_accel.h in the application's src/ (no other main()). -O2, UART 115200.
 * Save the UART output to a file and plot it with plot_bf.py.
 *
 * ---------------------------------------------------------------- maths
 * Beam b has 8 complex weights w_b; its output is y = w_b^H x, its error
 * e = d_b - y (d_b = pilot of user b), and complex LMS updates
 * w_b += mu * sum_n x(n) e*(n) once per block of LC snapshots.
 * With real numbers (I = Re, Q = Im):
 *     Re y = xr.wr + xi.wi            Im y = xi.wr - xr.wi
 *     Re dw = mu sum (xr er + xi ei)  Im dw = mu sum (xi er - xr ei)
 * All 8 beams are the 8 columns of one 16 x 8 weight matrix W = [Wi; Wr],
 * so every MMUL below uses all 64 PEs.
 *
 * One block (32 rows of LC values, sent by one DMA into Matrix A):
 *     rows 0..7 Re d (8 beams) | 8..15 Im x | 16..23 Re x | 24..31 Im d
 * Matrix B holds  -I | Wi | Wr | -Wi | -I  (40 rows), so with K = 24:
 *     R_re = [Re d; Im x; Re x]^T [-I; Wi; Wr]  = Re y - Re d   (MMUL TA)
 *     R_im = [Im x; Re x; Im d]^T [Wr; -Wi; -I] = Im y - Im d   (MMUL TA)
 *     G1 = [Im x; Re x] R_re,  G2 = [Im x; Re x] R_im           (MMUL)
 *     W  = A3 [W; W; G1; G2]   A3 = [I/2 I/2 -mu*I  mu*P]       (MMUL)
 *     -Wi = 0 - Wi                                              (VSUB)
 * R = y - d = -e, so the update with -mu is the LMS step. -1.0 = -32768 is
 * exact in Q15 and the two halves I/2 give an exact 1.0.
 *
 * ---------------------------------------------------------------- flows
 * (a) one program per block: the ARM loads the block, runs the program and
 *     reads r and w back; both are checked against the ARM after EVERY block
 *     and give the learning curve (error power per beam).
 * (b) stream: ONE RUN for all blocks. LOOP over the blocks; each pass WAITs
 *     for its block (DMA event), uses Matrix A rows 0 or 256 (ping/pong, PP),
 *     SIGNALs when the half is free, while the ARM loads the next block into
 *     the other half. The ARM only starts DMAs; w is read once at the end.
 * Both are checked bit-exact against the ARM and the Python model.
 *
 * Machine-readable lines for plot_bf.py start with '@'.
 * ========================================================================== */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "xil_cache.h"
#include "xtime_l.h"
#include "simd_drv.h"
#include "simd_isa.h"
#include "bf_data.h"

/* ------------------------------------------------------------ sizes */
#define LC      BF_LC                     /* snapshots per block            */
#define NBLK    BF_BLOCKS
#define NB      BF_BEAMS                  /* beams with a pilot             */
#define MUQ     BF_MU_Q15
#define XROWS   (4 * LC)                  /* BRAM rows of one block (32 x LC values) */
#define BLOCK(k) (&bf_xaug[(uint32_t)(k) * BF_BLOCK_VALUES])

#if (LC % 8) || (LC < 8) || (LC > 32)
#error "BF_LC must be a multiple of 8 between 8 and 32 - regenerate bf_data.h"
#endif
#if (NB < 1) || (NB > 8) || (NBLK < 1) || (NBLK > 255) || (BF_ANT != 8)
#error "bf_data.h: 8 antennas, 1..8 beams and 1..255 blocks are supported"
#endif

/* ------------------------------------------------------------ BRAM map */
/* Matrix A: block ping 0.., block pong 256.., constants in between        */
#define XA_PING    0
#define XA_PONG    256
#define A3_BASE    128                    /* 16 x 64 update constants: 128 rows */
#define ZERO_BASE  384                    /* 8 rows of zeros for VSUB           */
/* Matrix B */
#define B1_BASE    0                      /* -I | Wi | Wr | -Wi | -I (40 rows)  */
#define W_BASE     8                      /* Wi (8 rows), then Wr (8 rows)      */
#define WN_BASE    24                     /* -Wi                                */
#define R_BASE     40                     /* R_re (LC rows), R_im (LC rows)     */
#define U_BASE     (R_BASE + 2 * LC)      /* W, W, G1, G2: K = 64 of the update */
/* Matrix C */
#define CR_BASE    0                      /* R_re rows 0.., R_im rows LC..      */
#define CG_BASE    256                    /* G1 (16 rows), G2 (16 rows)         */
#define CW_BASE    384                    /* new W (16 rows: Wi, Wr)            */

#if (XROWS > A3_BASE) || (U_BASE % 8) || (U_BASE + 64 > MM_BRAM_ROWS)
#error "the block does not fit the BRAM map"
#endif

#define TMO       200000u                 /* us, ARM side                        */
#define WAIT_TMO  12207u                  /* x 1024 clocks = ~100 ms at 125 MHz  */

/* ------------------------------------------------------------ DDR buffers */
static int16_t a3_buf[16 * 64]   __attribute__((aligned(64)));
static int16_t zero_buf[8 * 8]   __attribute__((aligned(64)));
static int16_t b1_buf[40 * 8]    __attribute__((aligned(64)));
static int16_t u_buf[64 * 8]     __attribute__((aligned(64)));
static int16_t r_buf[2 * LC * 8] __attribute__((aligned(64)));
static int16_t w_buf[16 * 8]     __attribute__((aligned(64)));
static int16_t w_final[16 * 8];           /* hardware result shown at the end */

/* ------------------------------------------------------------ ARM reference state */
static int16_t rf_w[16][8];               /* [Wi; Wr] x beams                    */
static int16_t rf_wn[8][8];               /* -Wi as VSUB writes it (saturated)   */
static int16_t rf_rt[LC][8], rf_rb[LC][8];/* R_re, R_im of the last block        */
static int16_t ref_final[16][8];          /* after all blocks                    */

static uint32_t prog[64];
static double   nmse_hw[NBLK][8];         /* learning curve from flow (a)        */
static char     same_blk[NBLK];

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
    printf("@END\r\n");
    while (1) ;
}
#define CHK(call, what) do { int e_ = (call); if (e_) fail(what, e_); } while (0)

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

/* ============================================================ ARM reference */
/* The same integer maths as the hardware (48-bit sums, Q15 rounding,
 * saturation), so the results must agree bit for bit. Unused beams stay 0
 * in both, so only the NB beams with a pilot are computed here.            */
static void ref_reset(void)
{
    memset(rf_w, 0, sizeof(rf_w));
    memset(rf_wn, 0, sizeof(rf_wn));
    memset(rf_rt, 0, sizeof(rf_rt));
    memset(rf_rb, 0, sizeof(rf_rb));
}

static void ref_block(const int16_t *xa)
{
    const int16_t *dr = xa, *xi = xa + 8 * LC, *xr = xa + 16 * LC, *di = xa + 24 * LC;
    static int16_t g1[16][8], g2[16][8];

    for (int n = 0; n < LC; n++)                          /* r = y - d */
        for (int b = 0; b < NB; b++) {
            int64_t at = -32768LL * dr[b * LC + n];
            int64_t ab = -32768LL * di[b * LC + n];
            for (int m = 0; m < 8; m++) {
                int32_t vi = xi[m * LC + n], vr = xr[m * LC + n];
                at += vi * rf_w[m][b] + vr * rf_w[8 + m][b];      /* xi.wi + xr.wr  */
                ab += vi * rf_w[8 + m][b] + vr * rf_wn[m][b];     /* xi.wr - xr.wi  */
            }
            rf_rt[n][b] = q15_round(at);
            rf_rb[n][b] = q15_round(ab);
        }
    for (int k = 0; k < 16; k++) {                        /* G1, G2 = [xi; xr] r */
        const int16_t *u = (k < 8) ? &xi[k * LC] : &xr[(k - 8) * LC];
        for (int b = 0; b < NB; b++) {
            int64_t s1 = 0, s2 = 0;
            for (int n = 0; n < LC; n++) {
                s1 += (int32_t)u[n] * rf_rt[n][b];
                s2 += (int32_t)u[n] * rf_rb[n][b];
            }
            g1[k][b] = q15_round(s1);
            g2[k][b] = q15_round(s2);
        }
    }
    for (int k = 0; k < 16; k++)                          /* w = w - mu (G1 + P G2) */
        for (int b = 0; b < NB; b++) {
            int64_t acc = 32768LL * rf_w[k][b] - (int64_t)MUQ * g1[k][b];
            acc += (k < 8) ? (int64_t)MUQ * g2[k + 8][b] : -(int64_t)MUQ * g2[k - 8][b];
            rf_w[k][b] = q15_round(acc);
        }
    for (int m = 0; m < 8; m++)                           /* -Wi, saturated like VSUB */
        for (int b = 0; b < NB; b++) {
            int32_t v = -(int32_t)rf_w[m][b];
            rf_wn[m][b] = v > 32767 ? 32767 : (int16_t)v;
        }
}

/* ============================================================ set-up: constants, W = 0 */
static void hw_reset_state(void)
{
    memset(a3_buf, 0, sizeof(a3_buf));
    for (int k = 0; k < 16; k++) {
        a3_buf[k * 64 + k]      = 16384;                  /* 1/2 W */
        a3_buf[k * 64 + 16 + k] = 16384;                  /* 1/2 W */
        a3_buf[k * 64 + 32 + k] = (int16_t)(-MUQ);        /* -mu G1 */
        if (k < 8) a3_buf[k * 64 + 48 + k + 8] = (int16_t)MUQ;    /* Wi: +mu G2[xr] */
        else       a3_buf[k * 64 + 48 + k - 8] = (int16_t)(-MUQ); /* Wr: -mu G2[xi] */
    }
    memset(zero_buf, 0, sizeof(zero_buf));
    memset(b1_buf, 0, sizeof(b1_buf));
    for (int b = 0; b < 8; b++) {
        b1_buf[b * 8 + b]        = -32768;                /* rows 0..7   : -I */
        b1_buf[(32 + b) * 8 + b] = -32768;                /* rows 32..39 : -I */
    }
    memset(u_buf, 0, sizeof(u_buf));
    CHK(simd_load(SIMD_MAT_A, a3_buf, 128, A3_BASE), "load A3");
    CHK(simd_load(SIMD_MAT_A, zero_buf, 8, ZERO_BASE), "load zero rows");
    CHK(simd_load(SIMD_MAT_B, b1_buf, 40, B1_BASE), "load -I, W = 0");
    CHK(simd_load(SIMD_MAT_B, u_buf, 64, U_BASE), "load update operand");
}

/* ============================================================ programs */
/* one block; stream = 1 adds WAIT and SIGNAL, pp = F_PP for ping/pong */
static int emit_block(int n, uint32_t pp, int stream)
{
    if (stream) prog[n++] = I_WAIT(EV_LOAD_A, WAIT_TMO);            /* block has arrived */
    prog[n++] = I_CFG(LC, 8, 24);
    prog[n++] = I_MMUL(F_Q15 | F_TA | pp, CR_BASE,      XA_PING,      B1_BASE);       /* R_re */
    prog[n++] = I_MMUL(F_Q15 | F_TA | pp, CR_BASE + LC, XA_PING + LC, B1_BASE + 16);  /* R_im */
    prog[n++] = I_MOV(MEM_B, R_BASE, MEM_C, CR_BASE, 2 * LC);
    prog[n++] = I_CFG(16, 8, LC);
    prog[n++] = I_MMUL(F_Q15 | pp, CG_BASE,      XA_PING + LC, R_BASE);               /* G1 */
    prog[n++] = I_MMUL(F_Q15 | pp, CG_BASE + 16, XA_PING + LC, R_BASE + LC);          /* G2 */
    if (stream) prog[n++] = I_SIGNAL(0);                            /* A half is free */
    prog[n++] = I_MOV(MEM_B, U_BASE + 32, MEM_C, CG_BASE, 32);
    prog[n++] = I_CFG(16, 8, 64);
    prog[n++] = I_MMUL(F_Q15, CW_BASE, A3_BASE, U_BASE);                              /* new W */
    prog[n++] = I_MOV(MEM_B, W_BASE, MEM_C, CW_BASE, 16);
    prog[n++] = I_CFG(8, 8, 8);
    prog[n++] = I_VSUB(MEM_B, WN_BASE, MEM_A, ZERO_BASE, MEM_C, CW_BASE);              /* -Wi */
    prog[n++] = I_MOV(MEM_B, U_BASE,      MEM_C, CW_BASE, 16);
    prog[n++] = I_MOV(MEM_B, U_BASE + 16, MEM_C, CW_BASE, 16);
    return n;
}

static int build_block_program(void)
{
    int n = emit_block(0, 0, 0);
    prog[n++] = I_END();
    return n;
}

static int build_stream_program(void)
{
    int n = emit_block(1, F_PP, 1);                       /* body at 1.., LOOP at 0 */
    prog[0] = I_LOOP(NBLK, n - 1, PP_A);                  /* block k uses A half k & 1 */
    prog[n++] = I_END();
    return n;
}

static void print_program(int words)
{
    static const char mem[] = "ABCS";
    for (int i = 0; i < words; i++) {
        uint32_t w = prog[i], op = w >> 28, fl = (w >> 24) & 15u;
        uint32_t rd = (w >> 16) & 255u, r1 = (w >> 8) & 255u, r2 = w & 255u;
        printf("  %2d  %08lx  ", i, (unsigned long)w);
        switch (op) {
        case OP_END:    printf("END"); break;
        case OP_CFG:    printf("CFG    M=%lu N=%lu K=%lu", (unsigned long)rd, (unsigned long)r1, (unsigned long)r2); break;
        case OP_MMUL:   printf("MMUL   C[%lu] = A[%lu] * B[%lu]%s%s%s", (unsigned long)(rd & 63) * 8,
                               (unsigned long)(r1 & 63) * 8, (unsigned long)(r2 & 63) * 8,
                               (fl & F_Q15) ? " Q15" : "", (fl & F_TA) ? " TA" : "", (fl & F_PP) ? " PP" : ""); break;
        case OP_MOV:    printf("MOV    %c[%lu] <- %c[%lu], %lu rows", mem[rd >> 6], (unsigned long)(rd & 63) * 8,
                               mem[r1 >> 6], (unsigned long)(r1 & 63) * 8, (unsigned long)r2 * 8); break;
        case OP_VSUB:   printf("VSUB   %c[%lu] = %c[%lu] - %c[%lu]", mem[rd >> 6], (unsigned long)(rd & 63) * 8,
                               mem[r1 >> 6], (unsigned long)(r1 & 63) * 8, mem[r2 >> 6], (unsigned long)(r2 & 63) * 8); break;
        case OP_LOOP:   printf("LOOP   %lu times, body to %lu, ping/pong %s%s%s", (unsigned long)rd, (unsigned long)r1,
                               (fl & PP_A) ? "A" : "", (fl & PP_B) ? "B" : "", (fl & PP_C) ? "C" : ""); break;
        case OP_WAIT:   printf("WAIT   event %lu (DMA into A), timeout %lu x 1024 clocks", (unsigned long)rd,
                               (unsigned long)((r1 << 8) | r2)); break;
        case OP_SIGNAL: printf("SIGNAL %lu", (unsigned long)rd); break;
        default:        printf("opcode %lu", (unsigned long)op); break;
        }
        printf("\r\n");
    }
}

/* ============================================================ checks */
static int w_equal(const int16_t *hw, int16_t ref[16][8])
{
    for (int k = 0; k < 16; k++)
        for (int b = 0; b < 8; b++)
            if (hw[k * 8 + b] != ref[k][b]) return 0;
    return 1;
}

/* first difference between the hardware r / w and the ARM (flow a) */
static int first_report = 1;
static int compare_block(int blk)
{
    int ok = 1;
    for (int n = 0; n < LC && ok; n++)
        for (int b = 0; b < 8; b++) {
            int16_t ht = r_buf[n * 8 + b], hb = r_buf[(LC + n) * 8 + b];
            int16_t et = (b < NB) ? rf_rt[n][b] : 0, eb = (b < NB) ? rf_rb[n][b] : 0;
            if (ht != et || hb != eb) {
                if (first_report)
                    printf("  block %d: r differs at snapshot %d beam %d: hw %d/%d, ARM %d/%d (re/im)\r\n",
                           blk, n, b, ht, hb, et, eb);
                ok = 0;
                break;
            }
        }
    if (ok && !w_equal(w_buf, rf_w)) {
        if (first_report)
            for (int k = 0; k < 16; k++)
                for (int b = 0; b < 8; b++)
                    if (w_buf[k * 8 + b] != rf_w[k][b]) {
                        printf("  block %d: w differs at row %d beam %d: hw %d, ARM %d\r\n",
                               blk, k, b, w_buf[k * 8 + b], rf_w[k][b]);
                        k = 16;
                        break;
                    }
        ok = 0;
    }
    if (!ok) first_report = 0;
    return ok;
}

/* error power / pilot power of each beam in this block (r = -e) */
static void block_nmse(int blk, const int16_t *xa)
{
    for (int b = 0; b < NB; b++) {
        double e = 0.0, d = 0.0;
        for (int n = 0; n < LC; n++) {
            double rt = r_buf[n * 8 + b], rb = r_buf[(LC + n) * 8 + b];
            double dr = xa[b * LC + n], di = xa[(24 + b) * LC + n];
            e += rt * rt + rb * rb;
            d += dr * dr + di * di;
        }
        nmse_hw[blk][b] = d > 0.0 ? e / d : 0.0;
    }
}

/* ============================================================ flows */
/* (a) one program per block; returns the hardware time of all blocks (load,
 * run, read r and w back), without the ARM checks done after each block */
static XTime run_per_block(uint32_t *cycles, int *bad)
{
    XTime t0, t1, t_hw = 0;
    simd_prog_result_t r;
    uint32_t cyc = 0;

    ref_reset();
    hw_reset_state();
    *bad = 0;
    for (int k = 0; k < NBLK; k++) {
        XTime_GetTime(&t0);
        CHK(simd_load(SIMD_MAT_A, BLOCK(k), XROWS, XA_PING), "block -> A");
        CHK(simd_prog_run_at(0, TMO), "block program");
        CHK(simd_unload(r_buf, 2 * LC, CR_BASE), "r -> DDR");
        CHK(simd_unload(w_buf, 16, CW_BASE), "w -> DDR");
        XTime_GetTime(&t1);
        t_hw += t1 - t0;
        simd_prog_result(&r);
        cyc += r.cycles;
        ref_block(BLOCK(k));                              /* the ARM in lockstep */
        same_blk[k] = (char)compare_block(k);
        if (!same_blk[k]) (*bad)++;
        block_nmse(k, BLOCK(k));
    }
    *cycles = cyc;
    return t_hw;
}

/* (b) stream: one RUN for all blocks; returns the time, w_buf = final W */
static XTime run_stream(uint32_t *cycles)
{
    XTime t0, t1;
    simd_prog_result_t r;

    hw_reset_state();
    simd_event_clear(0xFF);                               /* forget the set-up loads */
    XTime_GetTime(&t0);
    CHK(simd_load(SIMD_MAT_A, BLOCK(0), XROWS, XA_PING), "block 0");
    CHK(simd_prog_start(), "stream RUN");
    for (int k = 1; k < NBLK; k++) {
        if (k >= 2) CHK(simd_wait_signal((uint32_t)(k - 1), TMO), "wait SIGNAL"); /* half k&1 free */
        CHK(simd_load(SIMD_MAT_A, BLOCK(k), XROWS, (k & 1) ? XA_PONG : XA_PING), "block k");
    }
    CHK(simd_wait(SIMD_EV_PROG, TMO), "stream END");
    XTime_GetTime(&t1);
    simd_prog_result(&r);
    *cycles = r.cycles;
    CHK(simd_unload(w_buf, 16, CW_BASE), "final W -> DDR");
    return t1 - t0;
}

static uint32_t irq_sum(const simd_stats_t *a, const simd_stats_t *b)
{
    return (b->irq_prog - a->irq_prog) + (b->irq_sig - a->irq_sig) + (b->irq_done - a->irq_done) +
           (b->irq_load_a - a->irq_load_a) + (b->irq_load_b - a->irq_load_b) +
           (b->irq_unload - a->irq_unload);
}

/* ============================================================ beam table */
/* response of beam b toward source s: |w_b^H a_s|^2 (w from 16 x 8 rows Wi, Wr) */
static double beam_gain(const int16_t *w, int b, int s)
{
    double hr = 0.0, hi = 0.0;
    for (int m = 0; m < 8; m++) {
        double wr = w[(8 + m) * 8 + b] / 32768.0, wi = w[m * 8 + b] / 32768.0;
        double ar = bf_steer[s * 16 + 2 * m] / 32767.0, ai = bf_steer[s * 16 + 2 * m + 1] / 32767.0;
        hr += wr * ar + wi * ai;                          /* conj(w) * a */
        hi += wr * ai - wi * ar;
    }
    return hr * hr + hi * hi;
}

/* gains need only the angles; the SINR also needs the source powers, which
 * only a generated scene has (BF_HAVE_SCENE)                               */
static void print_beams(const int16_t *w)
{
#if BF_NSRC > 0
    printf("\r\nResponse of each beam toward each source (dB, relative to its own user)\r\n");
    printf("beam");
    for (int s = 0; s < BF_NSRC; s++) {
        if (bf_src_beam[s] >= 0) printf("  user%d", bf_src_beam[s]);
        else                     printf("  jammer");
        printf("%+6.0f", bf_src_deg10[s] / 10.0);
    }
    printf(BF_HAVE_SCENE ? "   SINR in -> out (dB)\r\n" : "\r\n");
    for (int b = 0; b < NB; b++) {
        double own = 0.0, rest = 0.0, own_in = 0.0, rest_in = bf_noise_pow, wn = 0.0, g_own = 1e-30;
        double g[BF_NSRC];
        for (int s = 0; s < BF_NSRC; s++) {
            g[s] = beam_gain(w, b, s);
            if (bf_src_beam[s] == b) g_own = g[s];
        }
        printf("%4d", b);
        for (int s = 0; s < BF_NSRC; s++) {
            printf("  %12.1f", bf_src_beam[s] == b ? 0.0 : db(g[s] / g_own));
            if (bf_src_beam[s] == b) { own += bf_src_pow[s] * g[s];  own_in += bf_src_pow[s]; }
            else                     { rest += bf_src_pow[s] * g[s]; rest_in += bf_src_pow[s]; }
        }
        for (int k = 0; k < 16; k++) { double v = w[k * 8 + b] / 32768.0; wn += v * v; }
        rest += bf_noise_pow * wn;
        if (BF_HAVE_SCENE)
            printf("   %6.1f -> %5.1f", db(own_in / rest_in), db(own / (rest > 0.0 ? rest : 1e-30)));
        printf("\r\n");
    }
#else
    (void)w;
    printf("\r\n(no source angles in bf_data.h: beam table skipped, plot_bf.py draws the patterns)\r\n");
#endif
}

/* ============================================================ main */
int main(void)
{
    XTime t0, t1, t_arm, t_blk = 0, t_str = 0;
    int err, words, bad_blk = 0, minor, ran_blk = 0, ran_str = 0, str_ok = 0, py_ok = 0;
    uint32_t cyc_blk = 0, cyc_str = 0, irq_blk = 0, irq_str = 0;
    simd_stats_t s0, s1;

    printf("\r\n===== Adaptive beamforming: complex Block-LMS, 8 antennas, %d beam(s) =====\r\n", NB);
    printf("block %d snapshots x %d blocks, mu = %.6f, %d bytes per block (8 antennas I/Q + pilots)\r\n",
           LC, NBLK, MUQ / 32768.0, 2 * BF_BLOCK_VALUES);
    err = simd_init();
    if (err) { printf("simd_init: %s\r\n", simd_strerror(err)); return 1; }
    minor = simd_hw_minor();
    printf("HWCFG 0x%08lx\r\n", (unsigned long)mm_rd(MM_HWCFG));
    printf("@BF,ant=8,beams=%d,lc=%d,blocks=%d,mu_q15=%d,hwcfg=0x%08lx\r\n",
           NB, LC, NBLK, MUQ, (unsigned long)mm_rd(MM_HWCFG));
    if (minor < 5) {
        printf("ERROR: needs the v2.5 bitstream or later (MOV + vector lanes); v2.8 recommended\r\n");
        printf("@END\r\n");
        return 1;
    }

    /* ---------------- ARM reference, all blocks (timed) */
    ref_reset();
    XTime_GetTime(&t0);
    for (int k = 0; k < NBLK; k++) ref_block(BLOCK(k));
    XTime_GetTime(&t1);
    t_arm = t1 - t0;
    memcpy(ref_final, rf_w, sizeof(ref_final));
    {
        int ok = 1;
        for (int k = 0; k < 16; k++)
            for (int b = 0; b < 8; b++)
                if (ref_final[k][b] != bf_w_expect[k * 8 + b]) ok = 0;
        printf("ARM reference vs Python model: %s\r\n", ok ? "PASS (bit-exact)" : "FAIL (bf_data.h from another script version?)");
    }

    /* ---------------- (a) one program per block */
    words = build_block_program();
    printf("\r\n(a) program for one block (%d words):\r\n", words);
    print_program(words);
    CHK(simd_prog_load(prog, words), "block program load");
    simd_get_stats(&s0);
    t_blk = run_per_block(&cyc_blk, &bad_blk);
    simd_get_stats(&s1);
    irq_blk = irq_sum(&s0, &s1);
    memcpy(w_final, w_buf, sizeof(w_final));
    ran_blk = 1;

    printf("\r\nblock   error power / pilot power (dB) per beam          hw == ARM\r\n");
    for (int k = 0; k < NBLK; k++) {
        if (k < 3 || k % 10 == 0 || k == NBLK - 1 || !same_blk[k]) {
            printf("%5d ", k);
            for (int b = 0; b < NB; b++) printf(" %6.1f", db(nmse_hw[k][b]));
            printf("   %s\r\n", same_blk[k] ? "yes" : "NO");
        }
    }
    printf("(a) per block vs ARM: %s (%d of %d blocks differ)\r\n", bad_blk ? "FAIL" : "PASS", bad_blk, NBLK);

    /* ---------------- (b) stream, one RUN */
    if (minor < 7) {
        printf("\r\n(b) stream skipped: needs the v2.7 bitstream or later (LOOP/WAIT/SIGNAL)\r\n");
    } else {
        words = build_stream_program();
        printf("\r\n(b) stream program (%d words, ONE RUN for %d blocks):\r\n", words, NBLK);
        print_program(words);
        CHK(simd_prog_load(prog, words), "stream program load");
        simd_get_stats(&s0);
        t_str = run_stream(&cyc_str);
        simd_get_stats(&s1);
        irq_str = irq_sum(&s0, &s1);
        str_ok = w_equal(w_buf, ref_final);
        memcpy(w_final, w_buf, sizeof(w_final));
        ran_str = 1;
        printf("(b) stream: %lu SIGNALs, final W vs ARM: %s\r\n",
               (unsigned long)simd_sig_count(), str_ok ? "PASS" : "FAIL");
    }

    /* ---------------- final weights vs the Python model */
    py_ok = 1;
    for (int i = 0; i < 16 * 8; i++) if (w_final[i] != bf_w_expect[i]) py_ok = 0;
    printf("\r\nfinal weights (%s) vs Python model: %s\r\n", ran_str ? "stream" : "per block",
           py_ok ? "PASS (bit-exact)" : "FAIL");
    printf("beam  antenna weights w_m = re + j im (Q15 / 32768)\r\n");
    for (int b = 0; b < NB; b++) {
        printf("%4d ", b);
        for (int m = 0; m < 8; m++)
            printf(" %+.3f%+.3fj", w_final[(8 + m) * 8 + b] / 32768.0, w_final[m * 8 + b] / 32768.0);
        printf("\r\n");
    }
    print_beams(w_final);

    /* ---------------- timing */
    printf("\r\nper block (%d snapshots, %d beam(s))   time      vs ARM   interrupts   PL cycles\r\n", LC, NB);
    printf("ARM only                          %8.2f us   1.00x\r\n", us(t_arm) / NBLK);
    if (ran_blk)
        printf("(a) program per block, r/w read   %8.2f us   %5.2fx   %6.1f       %6lu\r\n",
               us(t_blk) / NBLK, t_blk ? (double)t_arm / t_blk : 0.0, (double)irq_blk / NBLK,
               (unsigned long)(cyc_blk / NBLK));
    if (ran_str)
        printf("(b) stream, one RUN               %8.2f us   %5.2fx   %6.1f       %6lu (incl. WAIT)\r\n",
               us(t_str) / NBLK, t_str ? (double)t_arm / t_str : 0.0, (double)irq_str / NBLK,
               (unsigned long)(cyc_str / NBLK));
    printf("PL compute per block: %lu cycles = %.2f us at %lu MHz (from (a))\r\n",
           (unsigned long)(cyc_blk / NBLK), (double)cyc_blk / NBLK / mm_clk_mhz(), (unsigned long)mm_clk_mhz());

    /* ---------------- machine-readable results for plot_bf.py */
    for (int k = 0; k < NBLK; k++) {
        printf("@MSE,%d", k);
        for (int b = 0; b < NB; b++) printf(",%.3f", db(nmse_hw[k][b]));
        printf("\r\n");
    }
    for (int b = 0; b < NB; b++) {
        printf("@W,%d", b);
        for (int m = 0; m < 8; m++) printf(",%d,%d", w_final[(8 + m) * 8 + b], w_final[m * 8 + b]);
        printf("\r\n");
    }
    printf("@T,arm_us=%.3f,block_us=%.3f,stream_us=%.3f,block_cycles=%lu,stream_cycles=%lu\r\n",
           us(t_arm) / NBLK, us(t_blk) / NBLK, ran_str ? us(t_str) / NBLK : 0.0,
           (unsigned long)(cyc_blk / NBLK), (unsigned long)(ran_str ? cyc_str / NBLK : 0));
    printf("@CHECK,per_block=%s,stream=%s,python=%s\r\n", bad_blk ? "FAIL" : "PASS",
           ran_str ? (str_ok ? "PASS" : "FAIL") : "SKIP", py_ok ? "PASS" : "FAIL");
    printf("@END\r\n===== done =====\r\n");
    return 0;
}
