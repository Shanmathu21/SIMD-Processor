/* ==========================================================================
 * simd_host.c - the accelerator as a C model on a PC (instruction level)
 *
 * Implements the API of simd_drv.h (and the register reads of mm_accel.h)
 * without hardware, so the board programs compile and run on a PC with the
 * stand-in Xilinx headers in sw/host/include, for example:
 *
 *   gcc -O2 -Isw/host/include -Isw -Isw/bf sw/bf/bf_prog.c sw/host/simd_host.c -o bf_host
 *   gcc -O2 -Isw/host/include -Isw -Isw/lms sw/lms/lms_prog.c sw/host/simd_host.c -o lms_host
 *   (old MinGW: add -fuse-ld=bfd if gcc cannot find 'ld')
 *
 * The model follows the RTL: mm_prog_ctrl.v (decoder, operand and size
 * checks, exception causes, LOOP stack, PP flips, events, SIGNAL),
 * mm_tile_ctrl.v / mm_writeback.v (BRAM layouts of A, A^T, B, C; 48-bit
 * sums, Q15 rounding, saturation) and mm_vector_unit.v (MOV, VSHIFT, lanes).
 * It does not model cycles (the CYCLES it reports are rough estimates) or
 * AXI / DMA timing. It checks programs and data layouts on a PC; it does not
 * replace the RTL simulation or the board.
 *
 * Order of PL against ARM, environment variable SIMD_HOST_ORDER:
 *   eager (default)  after every ARM action the program runs as far as it can
 *                    (the PL is much faster than the ARM)
 *   lazy             the program only advances while the ARM waits for it,
 *                    and stops as soon as the awaited SIGNAL count is reached
 *                    (the ARM is much faster than the PL)
 * A stream that gives the same result in both orders does not depend on
 * timing: for example, the ARM never overwrites a half still in use.
 * ========================================================================== */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "simd_drv.h"
#include "simd_isa.h"
#include "xtime_l.h"

#ifdef _WIN32
#include <windows.h>
#else
#include <time.h>
#endif

#define DEPTH   512                 /* rows per BRAM                     */
#define IDEPTH  64                  /* instruction words                 */
#define HWCFG   0x007D0209u         /* 125 MHz, v2.9 (lanes + loops + VSHIFT + any whole-row vector size) */
#define CLK_MHZ 125.0

/* ---------------------------------------------------------------- state */
static int16_t  mem[3][DEPTH * 8];  /* Matrix A, B, C: 8 int16 per row   */
static uint32_t imem[IDEPTH];

static int      running, done_f, fault_f, sat_f, waiting, abort_req;
static uint32_t pc, epc, cause, cycles, entry_reg;
static uint32_t cm, cn, ck;         /* sizes from CFG                    */
static int16_t  scalar;             /* SETS                              */
static int      sp;                 /* loop stack                        */
static uint32_t ls_start[4], ls_end[4], ls_cnt[4], ls_mask[4], ls_odd[4];
static uint32_t ev[8];              /* event counters, saturate at 15    */
static uint32_t sig_flags, sig_count;
static uint32_t wait_tmo;           /* timeout of the WAIT we are blocked in */

static uint32_t load_count[2], reg_status, reg_cycles;
static uint32_t pend;               /* driver events started, not yet waited for */
static simd_stats_t st;
static int      lazy;
static int      warned_overlap;

/* ---------------------------------------------------------------- timer */
void XTime_GetTime(XTime *t)
{
#ifdef _WIN32
    LARGE_INTEGER c;
    QueryPerformanceCounter(&c);
    *t = (XTime)c.QuadPart;
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    *t = (XTime)ts.tv_sec * 1000000000ull + (XTime)ts.tv_nsec;
#endif
}

uint64_t xtime_counts_per_second(void)
{
#ifdef _WIN32
    LARGE_INTEGER f;
    QueryPerformanceFrequency(&f);
    return (uint64_t)f.QuadPart;
#else
    return 1000000000ull;
#endif
}

/* ---------------------------------------------------------------- helpers */
static int16_t sat16(int64_t v, int *sat)
{
    if (v > 32767)  { *sat = 1; return 32767; }
    if (v < -32768) { *sat = 1; return -32768; }
    return (int16_t)v;
}

static int dim_ok(uint32_t d) { return d != 0 && (d & 7u) == 0; }
/* v2.9: vector ops and VSHIFT need only M*N to fill whole rows of 8 */
static int vdim_ok(uint32_t m, uint32_t n) { return m != 0 && n != 0 && ((m * n) & 7u) == 0; }

static uint32_t prog_status(void)
{
    return (running ? MM_PS_RUNNING : 0) | (done_f ? MM_PS_DONE : 0) | (fault_f ? MM_PS_FAULT : 0) |
           (sat_f ? MM_PS_SAT : 0) | (waiting ? MM_PS_WAITING : 0) | ((uint32_t)sp << 5);
}

static int stop_fault(uint32_t c)
{
    running = 0;  fault_f = 1;  waiting = 0;  abort_req = 0;
    cause = c;    epc = pc;
    st.irq_prog++;
    return 0;
}

/* C = A * B as the sequencer / write_back compute it */
static int mmul_exec(uint32_t M, uint32_t N, uint32_t K, uint32_t ab, uint32_t bb, uint32_t cb,
                     int ta, int q15)
{
    const int16_t *A = &mem[MEM_A][ab * 8], *B = &mem[MEM_B][bb * 8];
    int16_t *C = &mem[MEM_C][cb * 8];
    int sat = 0;
    for (uint32_t i = 0; i < M; i++)
        for (uint32_t j = 0; j < N; j++) {
            int64_t acc = 0;
            for (uint32_t k = 0; k < K; k++) {
                int32_t a = ta ? A[k * M + i] : A[i * K + k];     /* A^T stored K x M */
                acc += (int64_t)a * B[k * N + j];
            }
            if (q15) acc = (acc + 16384) >> 15;
            C[i * N + j] = sat16(acc, &sat);
        }
    return sat;
}

/* ---------------------------------------------------------------- next PC (S_NEXT) */
static int next_pc(void)
{
    while (sp && pc == ls_end[sp - 1]) {
        if (ls_cnt[sp - 1] != 1) {
            ls_cnt[sp - 1]--;
            ls_odd[sp - 1] ^= 1u;
            pc = ls_start[sp - 1];
            return 1;
        }
        sp--;                                   /* loop done: check the outer one */
    }
    if (pc == IDEPTH - 1) return stop_fault(EXC_PC);
    pc++;
    return 1;
}

/* ---------------------------------------------------------------- one instruction */
/* returns 1 = go on, 0 = stopped (END or fault), 2 = blocked in a WAIT */
static int step(void)
{
    uint32_t w, opc, flg, rd, rs1, rs2, mask, s_rd, s_rs1, s_rs2;
    int pp_on;

    if (abort_req) return stop_fault(EXC_ABORT);             /* S_FETCH */
    if (pc >= IDEPTH) return stop_fault(EXC_PC);
    w = imem[pc];
    opc = w >> 28;  flg = (w >> 24) & 15u;  rd = (w >> 16) & 255u;  rs1 = (w >> 8) & 255u;  rs2 = w & 255u;

    /* PP: on the 2nd, 4th, ... pass of the innermost loop, operands in its mask use the other half */
    mask  = sp ? ls_mask[sp - 1] : 0u;
    pp_on = (flg & F_PP) && sp && ls_odd[sp - 1];
    s_rd  = (rd  & 63u) ^ ((pp_on && ((mask >> (rd  >> 6)) & 1u)) ? 32u : 0u);
    s_rs1 = (rs1 & 63u) ^ ((pp_on && ((mask >> (rs1 >> 6)) & 1u)) ? 32u : 0u);
    s_rs2 = (rs2 & 63u) ^ ((pp_on && ((mask >> (rs2 >> 6)) & 1u)) ? 32u : 0u);

    switch (opc) {
    case OP_END:
        running = 0;  done_f = 1;  waiting = 0;
        st.irq_prog++;
        cycles += 2;
        return 0;

    case OP_CFG:
        if (flg) return stop_fault(EXC_OPERAND);
        cm = rd;  cn = rs1;  ck = rs2;
        cycles += 3;
        break;

    case OP_SETS:
        if (flg) return stop_fault(EXC_OPERAND);
        scalar = (int16_t)((rs1 << 8) | rs2);
        cycles += 3;
        break;

    case OP_VADD: case OP_VSUB: case OP_VMUL: case OP_VAXPY: {
        uint32_t dm = rd >> 6, xm = rs1 >> 6, ym = rs2 >> 6, rows, xb, yb, db;
        int q_ok = (opc == OP_VMUL || opc == OP_VAXPY), q = (int)(flg & 1u), vsat = 0;
        int16_t xr[8], yr[8];
        if ((flg & 6u) || (!q_ok && q) || dm == MEM_S || xm == MEM_S || ym == MEM_S || xm == ym)
            return stop_fault(EXC_OPERAND);
        rows = cm * cn / 8;  xb = s_rs1 * 8;  yb = s_rs2 * 8;  db = s_rd * 8;
        if (!vdim_ok(cm, cn) || xb + rows > DEPTH || yb + rows > DEPTH || db + rows > DEPTH)
            return stop_fault(EXC_SIZE);
        if (!warned_overlap && ((dm == xm && db != xb && db < xb + rows && xb < db + rows) ||
                                (dm == ym && db != yb && db < yb + rows && yb < db + rows))) {
            fprintf(stderr, "host: pc %u: vector destination overlaps a source at another row; "
                            "the result depends on the RTL pipeline\n", (unsigned)pc);
            warned_overlap = 1;
        }
        for (uint32_t r = 0; r < rows; r++) {                 /* read row r, then write it */
            memcpy(xr, &mem[xm][(xb + r) * 8], sizeof(xr));
            memcpy(yr, &mem[ym][(yb + r) * 8], sizeof(yr));
            for (int l = 0; l < 8; l++) {
                int64_t x = xr[l], y = yr[l], v;
                switch (opc) {
                case OP_VADD: v = x + y; break;
                case OP_VSUB: v = x - y; break;
                case OP_VMUL: v = x * y; break;
                default:      v = (int64_t)scalar * x + (q ? y * 32768 : y); break;
                }
                if (q) v = (v + 16384) >> 15;
                mem[dm][(db + r) * 8 + l] = sat16(v, &vsat);
            }
        }
        if (vsat) sat_f = 1;
        cycles += rows * ((dm == xm || dm == ym) ? 2u : 1u) + 12;
        break;
    }

    case OP_VSHIFT: {
        uint32_t dm = rd >> 6, sm = rs1 >> 6, rows, sh, src, dst;
        if ((flg & 7u) || dm == MEM_S || sm == MEM_S || dm == sm) return stop_fault(EXC_OPERAND);
        rows = cm * cn / 8;  sh = rs2 & 7u;  src = s_rs1 * 8 + (rs2 >> 3);  dst = s_rd * 8;
        if (!vdim_ok(cm, cn) || src + rows + (sh ? 1u : 0u) > DEPTH || dst + rows > DEPTH)
            return stop_fault(EXC_SIZE);
        memmove(&mem[dm][dst * 8], &mem[sm][src * 8 + sh], rows * 8 * sizeof(int16_t));
        cycles += rows + 10;
        break;
    }

    case OP_MMUL: {
        uint32_t ab = s_rs1 * 8, bb = s_rs2 * 8, cb = s_rd * 8;
        if ((flg & 4u) || (rd >> 6) != MEM_C || (rs1 >> 6) != MEM_A || (rs2 >> 6) != MEM_B)
            return stop_fault(EXC_OPERAND);
        if (!dim_ok(cm) || !dim_ok(cn) || !dim_ok(ck) || ab + cm * ck / 8 > DEPTH ||
            bb + ck * cn / 8 > DEPTH || cb + cm * cn / 8 > DEPTH)
            return stop_fault(EXC_SIZE);
        if (mmul_exec(cm, cn, ck, ab, bb, cb, (flg & F_TA) != 0, (flg & F_Q15) != 0)) sat_f = 1;
        cycles += cm * cn * ck / 64 + 30;
        break;
    }

    case OP_MOV: {
        uint32_t dm = rd >> 6, sm = rs1 >> 6;
        if ((flg & 7u) || dm == MEM_S || sm == MEM_S || dm == sm) return stop_fault(EXC_OPERAND);
        if (rs2 == 0 || s_rs1 + rs2 > DEPTH / 8 || s_rd + rs2 > DEPTH / 8) return stop_fault(EXC_SIZE);
        memmove(&mem[dm][s_rd * 64], &mem[sm][s_rs1 * 64], rs2 * 64 * sizeof(int16_t));
        cycles += rs2 * 8 + 8;
        break;
    }

    case OP_LOOP:
        if ((flg & 8u) || rs2 != 0 || rs1 <= pc || rs1 >= IDEPTH) return stop_fault(EXC_OPERAND);
        if (rd == 0) return stop_fault(EXC_SIZE);
        if (sp == 4 || (sp && rs1 > ls_end[sp - 1])) return stop_fault(EXC_LOOP);
        ls_start[sp] = pc + 1;  ls_end[sp] = rs1;  ls_cnt[sp] = rd;
        ls_mask[sp] = flg & 7u;  ls_odd[sp] = 0;  sp++;
        pc++;                                                   /* straight to FETCH */
        cycles += 3;
        return 1;

    case OP_WAIT:
        if (flg || (rd >> 3)) return stop_fault(EXC_OPERAND);
        if (ev[rd] == 0) {                                      /* blocked */
            waiting = 1;
            wait_tmo = (rs1 << 8) | rs2;
            return 2;
        }
        ev[rd]--;
        waiting = 0;
        cycles += 3;
        break;

    case OP_SIGNAL:
        if (flg || (rd >> 3)) return stop_fault(EXC_OPERAND);
        sig_flags |= 1u << rd;
        sig_count++;
        st.irq_sig++;
        cycles += 3;
        break;

    default:                                                    /* TRAP, MTRANS, 15 */
        return stop_fault(EXC_ILLEGAL);
    }
    return next_pc();
}

/* Run the program. want_sig: stop once sig_count >= n_sig. arm_waiting: the
 * ARM sits in a wait function (no events will come from it), so a WAIT with
 * a timeout shorter than the ARM's fires. Returns 1 if blocked in a WAIT.  */
static int advance(int want_sig, uint32_t n_sig, int arm_waiting, uint32_t arm_tmo_us)
{
    long guard = 0;
    while (running) {
        int r;
        if (want_sig && sig_count >= n_sig) return 0;
        r = step();
        if (r == 2) {
            double tmo_us = wait_tmo * 1024.0 / CLK_MHZ;
            if (!arm_waiting) return 1;
            if (wait_tmo != 0 && (arm_tmo_us == 0 || tmo_us < (double)arm_tmo_us)) {
                cycles += wait_tmo * 1024u;
                stop_fault(EXC_TIMEOUT);
                return 0;
            }
            return 1;                                           /* the ARM times out first */
        }
        if (++guard > 200000000L) {
            fprintf(stderr, "host: the program does not stop (pc %u)\n", (unsigned)pc);
            exit(2);
        }
    }
    return 0;
}

static void after_arm_action(void)
{
    if (running && !lazy) advance(0, 0, 0, 0);
}

static void after_arm_action_poll(void)
{
    if (running) advance(0, 0, 0, 0);
}

/* ================================================================ driver API */
int simd_init(void)
{
    const char *o = getenv("SIMD_HOST_ORDER");
    lazy = (o && strcmp(o, "lazy") == 0);
    memset(mem, 0, sizeof(mem));
    memset(imem, 0, sizeof(imem));
    memset(ev, 0, sizeof(ev));
    memset(&st, 0, sizeof(st));
    running = done_f = fault_f = sat_f = waiting = abort_req = 0;
    pc = epc = cause = cycles = entry_reg = 0;
    sp = 0;  sig_flags = sig_count = 0;  pend = 0;  reg_status = 0;
    fprintf(stderr, "host model of the accelerator (HWCFG 0x%08x), order: %s\n",
            (unsigned)HWCFG, lazy ? "lazy (ARM ahead of the PL)" : "eager (PL ahead of the ARM)");
    return SIMD_OK;
}

int simd_load_start(int mat, const int16_t *buf, int rows, int bram_row)
{
    int m = (mat == SIMD_MAT_B) ? 1 : 0;
    if (rows <= 0 || bram_row < 0 || bram_row + rows > MM_BRAM_ROWS || ((UINTPTR)buf & 15))
        return SIMD_E_ARG;
    memcpy(&mem[m][bram_row * 8], buf, (size_t)rows * 16);
    load_count[m] = (uint32_t)rows;
    if (ev[EV_LOAD_A + m] < 15) ev[EV_LOAD_A + m]++;          /* loader done -> event 6 / 7 */
    pend |= m ? SIMD_EV_LOAD_B : SIMD_EV_LOAD_A;
    if (m) st.irq_load_b++; else st.irq_load_a++;
    after_arm_action();
    return SIMD_OK;
}

int simd_unload_start(int16_t *buf, int rows, int bram_row)
{
    if (rows <= 0 || bram_row < 0 || bram_row + rows > MM_BRAM_ROWS || ((UINTPTR)buf & 15))
        return SIMD_E_ARG;
    memcpy(buf, &mem[MEM_C][bram_row * 8], (size_t)rows * 16);
    pend |= SIMD_EV_UNLOAD;
    st.irq_unload++;
    return SIMD_OK;
}

int simd_mmul_start(const simd_mmul_t *op)
{
    if (running) return SIMD_E_BUSY;
    reg_status = 0;
    if (!dim_ok(op->m) || !dim_ok(op->n) || !dim_ok(op->k) || op->m > 255 || op->n > 255 || op->k > 255 ||
        op->a_row + op->m * op->k / 8 > DEPTH || op->b_row + op->k * op->n / 8 > DEPTH ||
        op->c_row + op->m * op->n / 8 > DEPTH) {
        reg_status = MM_ST_DONE | MM_ST_ERR;
    } else {
        int sat = mmul_exec(op->m, op->n, op->k, op->a_row, op->b_row, op->c_row,
                            (op->opt & MM_OPT_TA) != 0, (op->opt & MM_OPT_Q15) != 0);
        reg_status = MM_ST_DONE | (sat ? MM_ST_SAT : 0);
        reg_cycles = op->m * op->n * op->k / 64 + 30;
    }
    pend |= SIMD_EV_DONE;
    st.irq_done++;
    return SIMD_OK;
}

int simd_wait(uint32_t events, uint32_t timeout_us)
{
    int err = SIMD_OK;
    events &= 0x3Fu;
    if (events & SIMD_EV_PROG) {
        if (!(pend & SIMD_EV_PROG)) return SIMD_E_TIMEOUT;     /* nothing was started */
        if (running) advance(0, 0, 1, timeout_us);
        if (running) return SIMD_E_TIMEOUT;
        pend &= ~SIMD_EV_PROG;
        if (sat_f) st.sat_count++;
        if (fault_f) { st.prog_faults++; err = SIMD_E_FAULT; }
        else         { st.prog_count++;  st.pe_cycles += cycles; }
    }
    if (events & SIMD_EV_SIG) {
        uint32_t n = sig_count + 1;                             /* the next SIGNAL */
        if (running) advance(1, n, 1, timeout_us);
        if (sig_count < n && !err) err = running ? SIMD_E_TIMEOUT : SIMD_E_ENDED;
    }
    for (uint32_t e = SIMD_EV_DONE; e <= SIMD_EV_UNLOAD; e <<= 1) {
        if (!(events & e)) continue;
        if (!(pend & e)) return SIMD_E_TIMEOUT;
        pend &= ~e;
        if (e == SIMD_EV_DONE) {
            st.last_status = reg_status;
            if (reg_status & MM_ST_ERR) { if (!err) err = SIMD_E_SIZE; }
            else {
                st.mmul_count++;  st.last_cycles = reg_cycles;  st.pe_cycles += reg_cycles;
                if (reg_status & MM_ST_SAT) st.sat_count++;
            }
        }
    }
    return err;
}

int simd_load(int mat, const int16_t *buf, int rows, int bram_row)
{
    int e = simd_load_start(mat, buf, rows, bram_row);
    return e ? e : simd_wait(mat == SIMD_MAT_B ? SIMD_EV_LOAD_B : SIMD_EV_LOAD_A, 100000u);
}

int simd_unload(int16_t *buf, int rows, int bram_row)
{
    int e = simd_unload_start(buf, rows, bram_row);
    return e ? e : simd_wait(SIMD_EV_UNLOAD, 100000u);
}

int simd_mmul(const simd_mmul_t *op)
{
    int e = simd_mmul_start(op);
    return e ? e : simd_wait(SIMD_EV_DONE, 100000u);
}

int simd_prog_supported(void) { return IDEPTH; }

int simd_prog_load_at(int addr, const uint32_t *code, int words)
{
    if (addr < 0 || words <= 0 || addr + words > IDEPTH) return SIMD_E_ARG;
    if (running) return SIMD_E_BUSY;
    memcpy(&imem[addr], code, (size_t)words * sizeof(uint32_t));
    return SIMD_OK;
}

int simd_prog_load(const uint32_t *code, int words) { return simd_prog_load_at(0, code, words); }

int simd_prog_start_at(int entry)
{
    if (entry < 0 || entry > 255) return SIMD_E_ARG;
    if (running) return SIMD_E_BUSY;
    entry_reg = (uint32_t)entry;
    pc = epc = entry_reg;
    running = 1;  done_f = fault_f = sat_f = waiting = abort_req = 0;
    cause = 0;  cycles = 0;  sp = 0;
    memset(ls_odd, 0, sizeof(ls_odd));
    sig_flags = 0;  sig_count = 0;
    pend |= SIMD_EV_PROG;
    after_arm_action();
    return SIMD_OK;
}

int simd_prog_start(void) { return simd_prog_start_at(0); }

int simd_prog_run_at(int entry, uint32_t timeout_us)
{
    int e = simd_prog_start_at(entry);
    return e ? e : simd_wait(SIMD_EV_PROG, timeout_us);
}

int simd_prog_run(uint32_t timeout_us) { return simd_prog_run_at(0, timeout_us); }

void simd_prog_abort(void)
{
    if (!running) return;
    if (waiting) stop_fault(EXC_ABORT);                        /* at once in a WAIT */
    else         abort_req = 1;                                /* before the next fetch */
}

void simd_prog_result(simd_prog_result_t *r)
{
    r->status = prog_status();
    r->pc     = pc;
    r->cause  = cause;
    r->exc_pc = epc;
    r->cycles = cycles;
}

const char *simd_exc_name(uint32_t c)
{
    switch (c) {
    case 0: return "none";
    case 1: return "ILLEGAL (TRAP or opcode not implemented)";
    case 2: return "OPERAND (wrong memory or reserved flags)";
    case 3: return "SIZE (bad M/N/K or matrix does not fit)";
    case 4: return "PC (ran past the end without END)";
    case 5: return "ABORT";
    case 6: return "LOOP (more than 4 nested, or an inner loop ends after its outer loop)";
    case 7: return "TIMEOUT (WAIT)";
    }
    return "unknown";
}

int simd_hw_minor(void) { return (int)(HWCFG & 0xFFu); }

void simd_event_set(uint32_t mask)
{
    for (int i = 0; i < 8; i++) if ((mask >> i) & 1u) ev[i] = ev[i] < 15 ? ev[i] + 1 : 15;
    after_arm_action();
}

void simd_event_clear(uint32_t mask)
{
    for (int i = 0; i < 8; i++) if ((mask >> i) & 1u) ev[i] = 0;
}

uint32_t simd_event_counts(void)
{
    uint32_t v = 0;
    for (int i = 0; i < 8; i++) v |= (ev[i] & 15u) << (4 * i);
    return v;
}

uint32_t simd_sig_count(void) { return sig_count; }
uint32_t simd_sig_flags(void) { return sig_flags; }

int simd_wait_signal(uint32_t n, uint32_t timeout_us)
{
    if (sig_count >= n) return SIMD_OK;
    if (running) advance(1, n, 1, timeout_us);
    if (sig_count >= n) return SIMD_OK;
    if (!running) return fault_f ? SIMD_E_FAULT : SIMD_E_ENDED;
    return SIMD_E_TIMEOUT;
}

void simd_get_stats(simd_stats_t *s) { *s = st; }

void simd_reset_stats(void)
{
    uint32_t a = st.irq_done, b = st.irq_load_a, c = st.irq_load_b, d = st.irq_unload,
             e = st.irq_prog, f = st.irq_sig;
    memset(&st, 0, sizeof(st));                 /* interrupt counts are never reset */
    st.irq_done = a;  st.irq_load_a = b;  st.irq_load_b = c;  st.irq_unload = d;
    st.irq_prog = e;  st.irq_sig = f;
}

const char *simd_strerror(int err)
{
    switch (err) {
    case SIMD_OK:          return "ok";
    case SIMD_E_NOHW:      return "INFO register wrong - FPGA not programmed or wrong base address";
    case SIMD_E_DMA_INIT:  return "DMA did not leave reset";
    case SIMD_E_GIC:       return "interrupt controller set-up failed";
    case SIMD_E_TIMEOUT:   return "timeout - interrupt never arrived";
    case SIMD_E_DMA:       return "DMA error (check DDR address / length)";
    case SIMD_E_SIZE:      return "accelerator refused the sizes or base rows";
    case SIMD_E_LOADCOUNT: return "loader received a wrong number of rows";
    case SIMD_E_BUSY:      return "accelerator or unloader busy";
    case SIMD_E_ARG:       return "bad argument";
    case SIMD_E_FAULT:     return "program stopped with an exception - see simd_prog_result()";
    case SIMD_E_NOPROG:    return "no program mode (or this feature) on the bitstream - program a newer one";
    case SIMD_E_ENDED:     return "program ended before that many SIGNALs";
    }
    return "unknown error";
}

void simd_print_irq_ids(void) { printf("interrupt IDs: (host model, no interrupts)\r\n"); }

/* ================================================================ registers (mm_rd / mm_wr) */
uint32_t Xil_In32(UINTPTR addr)
{
    uint32_t off;
    if (addr < (UINTPTR)MM_BASE || addr >= (UINTPTR)MM_BASE + 0x1000u) return 0;   /* DMAs: idle */
    off = (uint32_t)(addr - (UINTPTR)MM_BASE);
    if (off >= MM_IMEM && off < MM_IMEM + 4u * IDEPTH) return imem[(off - MM_IMEM) / 4];
    /* an ARM polling the status spends time: let the PL catch up (lazy order) */
    if (off == MM_STATUS || off == MM_PROG_STATUS || off == MM_PROG_PC) after_arm_action_poll();
    switch (off) {
    case MM_STATUS:       return (running ? MM_ST_BUSY : 0) | reg_status;
    case MM_INFO:         return 0x4D080200u;
    case MM_HWCFG:        return HWCFG;
    case MM_CYCLES:       return reg_cycles;
    case MM_LOAD_A_COUNT: return load_count[0];
    case MM_LOAD_B_COUNT: return load_count[1];
    case MM_PROG_STATUS:  return prog_status();
    case MM_PROG_PC:      return pc;
    case MM_EXC_CAUSE:    return cause;
    case MM_EXC_PC:       return epc;
    case MM_IMEM_DEPTH:   return IDEPTH;
    case MM_PROG_ENTRY:   return entry_reg;
    case MM_EVENT:        return simd_event_counts();
    case MM_SIG_FLAGS:    return sig_flags;
    case MM_SIG_COUNT:    return sig_count;
    }
    return 0;
}

void Xil_Out32(UINTPTR addr, uint32_t v)
{
    uint32_t off;
    if (addr < (UINTPTR)MM_BASE || addr >= (UINTPTR)MM_BASE + 0x1000u) return;
    off = (uint32_t)(addr - (UINTPTR)MM_BASE);
    if (off >= MM_IMEM && off < MM_IMEM + 4u * IDEPTH) {
        if (!running) imem[(off - MM_IMEM) / 4] = v;
        return;
    }
    switch (off) {
    case MM_PROG_CTRL:
        if (v & 2u) simd_prog_abort();
        if (v & 1u) simd_prog_start_at((int)entry_reg);
        break;
    case MM_PROG_ENTRY: entry_reg = v & 255u; break;
    case MM_EVENT:
        simd_event_clear((v >> 8) & 255u);
        if (v & 255u) simd_event_set(v & 255u);
        break;
    case MM_SIG_FLAGS: sig_flags &= ~v; break;
    default: break;
    }
}
