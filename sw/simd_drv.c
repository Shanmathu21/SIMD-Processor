/* ==========================================================================
 * simd_drv.c - interrupt-driven driver for the accelerator (v2.1)
 * See simd_drv.h for the API.
 *
 * How events work (no locks needed):
 *   each interrupt handler only INCREMENTS its own counter ev_cnt[i];
 *   the main program only writes ev_ack[i]. An event is pending while
 *   ev_cnt[i] != ev_ack[i]. One writer per variable, so no race between
 *   the handler and the main program.
 *
 * All four sources are level interrupts: the handler must clear the
 * source (IRQ_STAT for ctrl_regs, IOC/Err bits for the DMAs) before it
 * returns, or the interrupt fires again at once.
 * ========================================================================== */
#include <stdio.h>
#include "simd_drv.h"
#include "xscugic.h"
#include "xil_exception.h"
#include "xil_cache.h"
#include "xtime_l.h"

/* ---------------------------------------------------------------- interrupt IDs */
#if defined(XPAR_FABRIC_CTRL_REGS_IRQ_INTR)
  #define SIMD_IRQ_DONE    XPAR_FABRIC_CTRL_REGS_IRQ_INTR
#else
  #define SIMD_IRQ_DONE    61U
#endif
#if defined(XPAR_FABRIC_AXI_DMA_0_MM2S_INTROUT_INTR)
  #define SIMD_IRQ_LOAD_A  XPAR_FABRIC_AXI_DMA_0_MM2S_INTROUT_INTR
#else
  #define SIMD_IRQ_LOAD_A  62U
#endif
#if defined(XPAR_FABRIC_AXI_DMA_0_S2MM_INTROUT_INTR)
  #define SIMD_IRQ_UNLOAD  XPAR_FABRIC_AXI_DMA_0_S2MM_INTROUT_INTR
#else
  #define SIMD_IRQ_UNLOAD  63U
#endif
#if defined(XPAR_FABRIC_AXI_DMA_1_MM2S_INTROUT_INTR)
  #define SIMD_IRQ_LOAD_B  XPAR_FABRIC_AXI_DMA_1_MM2S_INTROUT_INTR
#else
  #define SIMD_IRQ_LOAD_B  64U
#endif

/* extra AXI DMA bits not in mm_accel.h */
#define DMA_CR_DLY_EN     (1u << 13)
#define DMA_CR_ERR_EN     (1u << 14)
#define DMA_SR_DLY_IRQ    (1u << 13)
#define DMA_SR_ERR_IRQ    (1u << 14)
#define DMA_SR_W1C        (DMA_SR_IOC | DMA_SR_DLY_IRQ | DMA_SR_ERR_IRQ)

#define GIC_PRIO          0xA0
#define GIC_LEVEL_HIGH    0x1

/* event index = bit number of SIMD_EV_* */
enum { EVI_DONE = 0, EVI_LOAD_A = 1, EVI_LOAD_B = 2, EVI_UNLOAD = 3, EVI_PROG = 4, EVI_SIG = 5, EVI_N = 6 };
#define EV_MASK ((1u << EVI_N) - 1u)

typedef struct {
    uint32_t base;          /* DMA base address        */
    uint32_t sr;            /* MM2S_SR or S2MM_SR      */
    int      evi;           /* event index it reports  */
} dma_src_t;

static const dma_src_t dma_src[3] = {
    { MM_DMA_A_BASE, DMA_MM2S_SR, EVI_LOAD_A },
    { MM_DMA_B_BASE, DMA_MM2S_SR, EVI_LOAD_B },
    { MM_DMA_A_BASE, DMA_S2MM_SR, EVI_UNLOAD },
};

static XScuGic           gic;
static int               inited;

/* written by the handlers */
static volatile uint32_t ev_cnt[EVI_N];
static volatile uint32_t dma_err_sr[EVI_N];   /* SR value of the last DMA error */
static volatile uint32_t done_status, done_cycles;
static volatile int      prog_pending;        /* set by main before RUN, cleared by the handler */
static volatile int      mmul_pending;        /* set by main before START, cleared by the handler */
static volatile uint32_t sig_seen, sig_bits;  /* v2.7: SIG_COUNT / SIG_FLAGS seen by the handler */
static volatile simd_prog_result_t prog_res;  /* filled by the handler at END / fault */

/* written by the main program */
static uint32_t ev_ack[EVI_N];
static int      expect_rows[EVI_N];
static int16_t *unload_buf;
static int      unload_bytes;
static simd_stats_t st;

/* ================================================================ interrupt handlers */
/* ctrl_regs interrupt - one line, three sources:
 *   - a register-mode multiply finished or was refused  (mmul_pending)
 *   - a program reached END or faulted                    (prog_pending, not RUNNING)
 *   - v2.7: the program executed SIGNAL and keeps running (SIG_COUNT changed)
 * The interrupt is cleared FIRST and the sources are read after that: an event
 * that happens after the clear raises the interrupt again, so nothing is lost,
 * and an interrupt that finds nothing new changes nothing. */
static void isr_done(void *ref)
{
    uint32_t sc;
    (void)ref;
    mm_wr(MM_IRQ_STAT, 1);          /* W1C: drop the level interrupt   */
    (void)mm_rd(MM_IRQ_STAT);       /* make sure the write has landed  */

    sc = mm_rd(MM_SIG_COUNT);       /* reads 0 on bitstreams before v2.7 */
    if (sc != sig_seen) {
        uint32_t f = mm_rd(MM_SIG_FLAGS);
        if (f) mm_wr(MM_SIG_FLAGS, f);
        sig_bits |= f;
        sig_seen  = sc;
        ev_cnt[EVI_SIG]++;
    }
    if (prog_pending) {
        uint32_t ps = mm_rd(MM_PROG_STATUS);
        if (!(ps & MM_PS_RUNNING)) {
            prog_res.status = ps;
            prog_res.pc     = mm_rd(MM_PROG_PC);
            prog_res.cause  = mm_rd(MM_EXC_CAUSE);
            prog_res.exc_pc = mm_rd(MM_EXC_PC);
            prog_res.cycles = mm_rd(MM_CYCLES);
            prog_pending = 0;
            ev_cnt[EVI_PROG]++;
        }
    } else if (mmul_pending) {
        uint32_t s = mm_rd(MM_STATUS);
        if (s & MM_ST_DONE) {
            done_status  = s;
            done_cycles  = mm_rd(MM_CYCLES);
            mmul_pending = 0;
            ev_cnt[EVI_DONE]++;
        }
    }
}

static void isr_dma(void *ref)
{
    const dma_src_t *s = (const dma_src_t *)ref;
    uint32_t sr = Xil_In32(s->base + s->sr);
    Xil_Out32(s->base + s->sr, sr & DMA_SR_W1C);
    (void)Xil_In32(s->base + s->sr);
    if (sr & DMA_SR_ERR_MASK) dma_err_sr[s->evi] = sr;
    ev_cnt[s->evi]++;
}

/* ================================================================ set-up */
static int gic_attach(uint32_t id, Xil_InterruptHandler h, void *ref)
{
    XScuGic_SetPriorityTriggerType(&gic, id, GIC_PRIO, GIC_LEVEL_HIGH);
    if (XScuGic_Connect(&gic, id, h, ref) != XST_SUCCESS) return -1;
    XScuGic_Enable(&gic, id);
    return 0;
}

int simd_init(void)
{
    XScuGic_Config *cfg;

    if (mm_rd(MM_INFO) != 0x4D080200u) return SIMD_E_NOHW;

    /* quiet the sources before the GIC is armed */
    mm_wr(MM_IRQ_EN, 0);
    mm_wr(MM_IRQ_STAT, 1);
    if (mm_dma_init(MM_DMA_A_BASE, 1) || mm_dma_init(MM_DMA_B_BASE, 0)) return SIMD_E_DMA_INIT;
    Xil_Out32(MM_DMA_A_BASE + DMA_MM2S_CR, DMA_CR_RUN | DMA_CR_IOC_EN | DMA_CR_ERR_EN);
    Xil_Out32(MM_DMA_A_BASE + DMA_S2MM_CR, DMA_CR_RUN | DMA_CR_IOC_EN | DMA_CR_ERR_EN);
    Xil_Out32(MM_DMA_B_BASE + DMA_MM2S_CR, DMA_CR_RUN | DMA_CR_IOC_EN | DMA_CR_ERR_EN);
    for (int i = 0; i < 3; i++)
        Xil_Out32(dma_src[i].base + dma_src[i].sr, DMA_SR_W1C);

    for (int i = 0; i < EVI_N; i++) { ev_ack[i] = ev_cnt[i]; dma_err_sr[i] = 0; }
    prog_pending = 0;
    mmul_pending = 0;
    sig_seen = 0;
    sig_bits = 0;

    if (!inited) {
        cfg = XScuGic_LookupConfig(XPAR_SCUGIC_SINGLE_DEVICE_ID);
        if (!cfg) return SIMD_E_GIC;
        if (XScuGic_CfgInitialize(&gic, cfg, cfg->CpuBaseAddress) != XST_SUCCESS) return SIMD_E_GIC;

        Xil_ExceptionInit();
        Xil_ExceptionRegisterHandler(XIL_EXCEPTION_ID_INT,
                                     (Xil_ExceptionHandler)XScuGic_InterruptHandler, &gic);

        if (gic_attach(SIMD_IRQ_DONE,   isr_done, NULL)                 ||
            gic_attach(SIMD_IRQ_LOAD_A, isr_dma,  (void *)&dma_src[0])  ||
            gic_attach(SIMD_IRQ_LOAD_B, isr_dma,  (void *)&dma_src[1])  ||
            gic_attach(SIMD_IRQ_UNLOAD, isr_dma,  (void *)&dma_src[2]))
            return SIMD_E_GIC;

        Xil_ExceptionEnable();
        inited = 1;
    }
    mm_wr(MM_IRQ_EN, 1);
    simd_reset_stats();
    return SIMD_OK;
}

/* ================================================================ start functions */
int simd_load_start(int mat, const int16_t *buf, int rows, int bram_row)
{
    int evi = mat == SIMD_MAT_B ? EVI_LOAD_B : EVI_LOAD_A;
    uint32_t dma = mat == SIMD_MAT_B ? MM_DMA_B_BASE : MM_DMA_A_BASE;

    if (rows <= 0 || bram_row < 0 || bram_row + rows > MM_BRAM_ROWS || ((UINTPTR)buf & 15))
        return SIMD_E_ARG;

    Xil_DCacheFlushRange((UINTPTR)buf, rows * 16);
    expect_rows[evi] = rows;
    dma_err_sr[evi]  = 0;
    ev_ack[evi]      = ev_cnt[evi];                 /* forget any old event */
    mm_wr(mat == SIMD_MAT_B ? MM_LOAD_B_ADDR : MM_LOAD_A_ADDR, bram_row);   /* re-arms loader */
    Xil_Out32(dma + DMA_MM2S_SA, (uint32_t)(UINTPTR)buf);
    Xil_Out32(dma + DMA_MM2S_LEN, rows * 16);       /* starts the transfer */
    return SIMD_OK;
}

int simd_unload_start(int16_t *buf, int rows, int bram_row)
{
    if (rows <= 0 || bram_row < 0 || bram_row + rows > MM_BRAM_ROWS || ((UINTPTR)buf & 15))
        return SIMD_E_ARG;
    if (mm_rd(MM_STATUS) & MM_ST_UNLOAD_BUSY) return SIMD_E_BUSY;

    /* write back dirty lines now so they cannot overwrite the DMA data later */
    Xil_DCacheFlushRange((UINTPTR)buf, rows * 16);
    unload_buf   = buf;
    unload_bytes = rows * 16;
    dma_err_sr[EVI_UNLOAD] = 0;
    ev_ack[EVI_UNLOAD]     = ev_cnt[EVI_UNLOAD];
    Xil_Out32(MM_DMA_A_BASE + DMA_S2MM_DA, (uint32_t)(UINTPTR)buf);
    Xil_Out32(MM_DMA_A_BASE + DMA_S2MM_LEN, rows * 16);     /* arm the DMA first */
    mm_wr(MM_UNLOAD_ADDR, bram_row);
    mm_wr(MM_UNLOAD_ROWS, rows);                             /* starts the stream */
    return SIMD_OK;
}

int simd_mmul_start(const simd_mmul_t *op)
{
    if (mm_rd(MM_STATUS) & MM_ST_BUSY) return SIMD_E_BUSY;
    mm_wr(MM_DIM_M, op->m);      mm_wr(MM_DIM_N, op->n);      mm_wr(MM_DIM_K, op->k);
    mm_wr(MM_A_BASE, op->a_row); mm_wr(MM_B_BASE, op->b_row); mm_wr(MM_C_BASE, op->c_row);
    mm_wr(MM_OPTIONS, op->opt);
    ev_ack[EVI_DONE] = ev_cnt[EVI_DONE];
    mmul_pending = 1;            /* the next ctrl interrupt is ours */
    mm_wr(MM_CTRL, 1);           /* a refused size also raises the interrupt (ERR) */
    return SIMD_OK;
}

/* ================================================================ completion */
static int finish(int evi)
{
    switch (evi) {
    case EVI_DONE: {
        uint32_t s = done_status;
        st.last_status = s;
        if (s & MM_ST_ERR) return SIMD_E_SIZE;
        st.mmul_count++;
        st.last_cycles = done_cycles;
        st.pe_cycles  += done_cycles;
        if (s & MM_ST_SAT) st.sat_count++;
        return SIMD_OK;
    }
    case EVI_LOAD_A:
    case EVI_LOAD_B:
        if (dma_err_sr[evi]) return SIMD_E_DMA;
        if ((int)mm_rd(evi == EVI_LOAD_A ? MM_LOAD_A_COUNT : MM_LOAD_B_COUNT) != expect_rows[evi])
            return SIMD_E_LOADCOUNT;
        return SIMD_OK;
    case EVI_UNLOAD:
        if (dma_err_sr[evi]) return SIMD_E_DMA;
        Xil_DCacheInvalidateRange((UINTPTR)unload_buf, unload_bytes);
        return SIMD_OK;
    case EVI_PROG:
        if (prog_res.status & MM_PS_SAT) st.sat_count++;
        if (prog_res.status & MM_PS_FAULT) { st.prog_faults++; return SIMD_E_FAULT; }
        st.prog_count++;
        st.pe_cycles += prog_res.cycles;
        return SIMD_OK;
    }
    return SIMD_E_ARG;
}

int simd_wait(uint32_t events, uint32_t timeout_us)
{
    XTime t0, now;
    XTime limit = (XTime)timeout_us * (COUNTS_PER_SECOND / 1000000u);
    uint32_t pending = events & EV_MASK;
    int err = SIMD_OK;

    XTime_GetTime(&t0);
    while (pending) {
        for (int i = 0; i < EVI_N; i++) {
            if ((pending & (1u << i)) && ev_cnt[i] != ev_ack[i]) {
                int e;
                ev_ack[i] = ev_cnt[i];
                pending  &= ~(1u << i);
                e = finish(i);
                if (e && !err) err = e;
            }
        }
        if (pending && timeout_us) {
            XTime_GetTime(&now);
            if (now - t0 > limit) return SIMD_E_TIMEOUT;
        }
    }
    return err;
}

/* ================================================================ blocking versions */
#define SIMD_TIMEOUT_US 100000u

int simd_load(int mat, const int16_t *buf, int rows, int bram_row)
{
    int e = simd_load_start(mat, buf, rows, bram_row);
    return e ? e : simd_wait(mat == SIMD_MAT_B ? SIMD_EV_LOAD_B : SIMD_EV_LOAD_A, SIMD_TIMEOUT_US);
}

int simd_unload(int16_t *buf, int rows, int bram_row)
{
    int e = simd_unload_start(buf, rows, bram_row);
    return e ? e : simd_wait(SIMD_EV_UNLOAD, SIMD_TIMEOUT_US);
}

int simd_mmul(const simd_mmul_t *op)
{
    int e = simd_mmul_start(op);
    return e ? e : simd_wait(SIMD_EV_DONE, SIMD_TIMEOUT_US);
}

/* ================================================================ program mode (v2.2) */
int simd_prog_supported(void)
{
    return (int)mm_rd(MM_IMEM_DEPTH);           /* reads 0 on a v2 bitstream */
}

int simd_prog_load_at(int addr, const uint32_t *code, int words)
{
    int depth = simd_prog_supported();
    if (!depth) return SIMD_E_NOPROG;
    if (addr < 0 || words <= 0 || addr + words > depth) return SIMD_E_ARG;
    if (mm_rd(MM_PROG_STATUS) & MM_PS_RUNNING) return SIMD_E_BUSY;
    for (int i = 0; i < words; i++) mm_wr(MM_IMEM + 4u * (addr + i), code[i]);
    for (int i = 0; i < words; i++)             /* read back: catches a wrong bitstream */
        if (mm_rd(MM_IMEM + 4u * (addr + i)) != code[i]) return SIMD_E_NOPROG;
    return SIMD_OK;
}

int simd_prog_load(const uint32_t *code, int words)
{
    return simd_prog_load_at(0, code, words);
}

static int entry_now = -1;                       /* last value written to PROG_ENTRY */

int simd_prog_start_at(int entry)
{
    if (!simd_prog_supported()) return SIMD_E_NOPROG;
    if (entry < 0 || entry > 255) return SIMD_E_ARG;
    if (mm_rd(MM_STATUS) & MM_ST_BUSY) return SIMD_E_BUSY;   /* multiply or program running */
    if (entry != entry_now) {
        mm_wr(MM_PROG_ENTRY, (uint32_t)entry);
        /* a v2.2 bitstream has no PROG_ENTRY (reads 0): only entry 0 works there */
        if ((int)mm_rd(MM_PROG_ENTRY) != entry) return SIMD_E_NOPROG;
        entry_now = entry;
    }
    ev_ack[EVI_PROG] = ev_cnt[EVI_PROG];
    sig_seen = 0;                                /* SIG_COUNT restarts at RUN (v2.7) */
    sig_bits = 0;
    prog_pending = 1;                            /* the program's END / fault is ours */
    mm_wr(MM_PROG_CTRL, 1);
    return SIMD_OK;
}

int simd_prog_start(void)
{
    return simd_prog_start_at(0);
}

int simd_prog_run_at(int entry, uint32_t timeout_us)
{
    int e = simd_prog_start_at(entry);
    return e ? e : simd_wait(SIMD_EV_PROG, timeout_us);
}

int simd_prog_run(uint32_t timeout_us)
{
    return simd_prog_run_at(0, timeout_us);
}

void simd_prog_abort(void)
{
    mm_wr(MM_PROG_CTRL, 2);
}

void simd_prog_result(simd_prog_result_t *r)
{
    r->status = prog_res.status;
    r->pc     = prog_res.pc;
    r->cause  = prog_res.cause;
    r->exc_pc = prog_res.exc_pc;
    r->cycles = prog_res.cycles;
}

const char *simd_exc_name(uint32_t cause)
{
    switch (cause) {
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

/* ================================================================ v2.7: events and signals */
int simd_hw_minor(void)
{
    return (int)(mm_rd(MM_HWCFG) & 0xFFu);      /* 0: v2 / v2.2, 4: v2.4, 5: v2.5, 7: v2.7 */
}

void simd_event_set(uint32_t mask)               /* add 1 to each event in mask */
{
    mm_wr(MM_EVENT, mask & 0xFFu);
}

void simd_event_clear(uint32_t mask)             /* set those event counters to 0 */
{
    mm_wr(MM_EVENT, (mask & 0xFFu) << 8);
}

uint32_t simd_event_counts(void)                 /* 8 x 4-bit counters */
{
    return mm_rd(MM_EVENT);
}

uint32_t simd_sig_count(void)  { return sig_seen; }
uint32_t simd_sig_flags(void)  { return sig_bits; }

int simd_wait_signal(uint32_t n, uint32_t timeout_us)
{
    XTime t0, now;
    XTime limit = (XTime)timeout_us * (COUNTS_PER_SECOND / 1000000u);

    XTime_GetTime(&t0);
    while (sig_seen < n) {
        if (!prog_pending)                       /* the program stopped; its last SIGNAL */
            return sig_seen >= n ? SIMD_OK :     /* may have come with END               */
                   (prog_res.status & MM_PS_FAULT) ? SIMD_E_FAULT : SIMD_E_ENDED;
        if (timeout_us) {
            XTime_GetTime(&now);
            if (now - t0 > limit) return SIMD_E_TIMEOUT;
        }
    }
    return SIMD_OK;
}

/* ================================================================ info */
void simd_get_stats(simd_stats_t *s)
{
    *s = st;
    s->irq_done   = ev_cnt[EVI_DONE];
    s->irq_load_a = ev_cnt[EVI_LOAD_A];
    s->irq_load_b = ev_cnt[EVI_LOAD_B];
    s->irq_unload = ev_cnt[EVI_UNLOAD];
    s->irq_prog   = ev_cnt[EVI_PROG];
    s->irq_sig    = ev_cnt[EVI_SIG];
}

void simd_reset_stats(void)
{
    simd_stats_t z = {0};
    st = z;     /* interrupt counts (ev_cnt) are never reset: they count since power-on */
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

void simd_print_irq_ids(void)
{
    printf("interrupt IDs: done %u, load A %u, load B %u, unload %u\r\n",
           (unsigned)SIMD_IRQ_DONE, (unsigned)SIMD_IRQ_LOAD_A,
           (unsigned)SIMD_IRQ_LOAD_B, (unsigned)SIMD_IRQ_UNLOAD);
}
