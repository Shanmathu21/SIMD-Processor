/* ==========================================================================
 * simd_drv.h - interrupt-driven driver for the accelerator (v2.1)
 *
 * Software only: runs on the v2 bitstream, no hardware change.
 * Instead of polling STATUS and the DMA status registers, the four PL
 * interrupts are connected to the ARM's interrupt controller (GIC):
 *
 *   IRQ_F2P[0]  ID 61  ctrl_regs        multiply finished or refused
 *   IRQ_F2P[1]  ID 62  DMA 0 MM2S       A loaded into Matrix A BRAM
 *   IRQ_F2P[2]  ID 63  DMA 0 S2MM       C unloaded to DDR
 *   IRQ_F2P[3]  ID 64  DMA 1 MM2S       B loaded into Matrix B BRAM
 *
 * Usage
 *   simd_init();                                   once
 *   simd_load_start(SIMD_MAT_A, A, rows, row);     start any number of jobs
 *   simd_load_start(SIMD_MAT_B, B, rows, row);
 *   ... ARM does other work ...
 *   simd_wait(SIMD_EV_LOAD_A | SIMD_EV_LOAD_B, timeout_us);
 *
 * Every function returns SIMD_OK (0) or a negative SIMD_E_* code;
 * simd_strerror() turns it into text.
 *
 * Vitis: add simd_drv.c, simd_drv.h and mm_accel.h to the application's src/
 * together with ONE program that has a main() (for example test_irq.c).
 * Do not mix with the polling helpers of mm_accel.h on the same DMA: the
 * interrupt handlers clear the DMA "done" bits those helpers poll for.
 * ========================================================================== */
#ifndef SIMD_DRV_H
#define SIMD_DRV_H

#include <stdint.h>
#include "xparameters.h"

#if !defined(MM_BASE) && defined(XPAR_CTRL_REGS_BASEADDR)
  #define MM_BASE XPAR_CTRL_REGS_BASEADDR
#endif
#include "mm_accel.h"

/* ---------------------------------------------------------------- which matrix a load goes to */
#define SIMD_MAT_A      0           /* DMA 0 MM2S -> Matrix A BRAM */
#define SIMD_MAT_B      1           /* DMA 1 MM2S -> Matrix B BRAM */

/* ---------------------------------------------------------------- events for simd_wait() */
#define SIMD_EV_DONE    (1u << 0)   /* multiply finished (or refused)  */
#define SIMD_EV_LOAD_A  (1u << 1)   /* A load complete                 */
#define SIMD_EV_LOAD_B  (1u << 2)   /* B load complete                 */
#define SIMD_EV_UNLOAD  (1u << 3)   /* C unload complete, cache clean  */
#define SIMD_EV_PROG    (1u << 4)   /* program reached END or faulted  (v2.2) */
#define SIMD_EV_SIG     (1u << 5)   /* program executed SIGNAL         (v2.7) */
#define SIMD_EV_LOAD    (SIMD_EV_LOAD_A | SIMD_EV_LOAD_B)

/* ---------------------------------------------------------------- return codes */
#define SIMD_OK            0
#define SIMD_E_NOHW       -1        /* INFO register wrong: FPGA not programmed      */
#define SIMD_E_DMA_INIT   -2        /* a DMA did not come out of reset               */
#define SIMD_E_GIC        -3        /* interrupt controller set-up failed            */
#define SIMD_E_TIMEOUT    -4        /* the event did not arrive in time              */
#define SIMD_E_DMA        -5        /* DMA reported an error (needs simd_init again) */
#define SIMD_E_SIZE       -6        /* hardware refused the sizes / base rows        */
#define SIMD_E_LOADCOUNT  -7        /* loader received a different number of rows    */
#define SIMD_E_BUSY       -8        /* accelerator or unloader still busy            */
#define SIMD_E_ARG        -9        /* bad argument (rows, alignment)                */
#define SIMD_E_FAULT     -10        /* program stopped with an exception (v2.2)      */
#define SIMD_E_NOPROG    -11        /* bitstream lacks program mode / this feature   */
#define SIMD_E_ENDED     -12        /* program ended before that many SIGNALs (v2.7) */

/* one multiply  C(m x n) = A(m x k) * B(k x n); rows are BRAM rows (0..511) */
typedef struct {
    uint32_t m, n, k;               /* multiples of 8, at most 248            */
    uint32_t a_row, b_row, c_row;   /* first BRAM row of each matrix          */
    uint32_t opt;                   /* MM_OPT_Q15 and/or MM_OPT_TA            */
} simd_mmul_t;

/* result of the last program (v2.2) */
typedef struct {
    uint32_t status;                /* PROG_STATUS: MM_PS_*                   */
    uint32_t pc;                    /* PC when it stopped                     */
    uint32_t cause;                 /* EXC_* (simd_isa.h), 0 if no fault      */
    uint32_t exc_pc;                /* address of the faulting instruction    */
    uint32_t cycles;                /* clocks from RUN to END / fault         */
} simd_prog_result_t;

typedef struct {
    uint32_t irq_done, irq_load_a, irq_load_b, irq_unload;  /* interrupts taken   */
    uint32_t irq_prog;              /* program END / fault interrupts         */
    uint32_t irq_sig;               /* interrupts that brought new SIGNALs    */
    uint32_t mmul_count;            /* register-mode multiplies completed     */
    uint32_t prog_count;            /* programs that reached END              */
    uint32_t prog_faults;           /* programs that stopped with a fault     */
    uint32_t sat_count;             /* multiplies that saturated              */
    uint64_t pe_cycles;             /* sum of CYCLES over all multiplies      */
    uint32_t last_cycles;           /* CYCLES of the last multiply            */
    uint32_t last_status;           /* STATUS read in the last done interrupt */
} simd_stats_t;

int  simd_init(void);

/* non-blocking: start, then simd_wait() for the matching event */
int  simd_load_start(int mat, const int16_t *buf, int rows, int bram_row);
int  simd_unload_start(int16_t *buf, int rows, int bram_row);
int  simd_mmul_start(const simd_mmul_t *op);
int  simd_wait(uint32_t events, uint32_t timeout_us);   /* 0 = wait forever */

/* blocking versions */
int  simd_load(int mat, const int16_t *buf, int rows, int bram_row);
int  simd_unload(int16_t *buf, int rows, int bram_row);
int  simd_mmul(const simd_mmul_t *op);

/* program mode (v2.2): needs the v2.2 bitstream */
int  simd_prog_supported(void);                         /* instruction words, 0 = none */
int  simd_prog_load(const uint32_t *code, int words);   /* writes + verifies IMEM      */
int  simd_prog_start(void);                             /* RUN; then simd_wait(SIMD_EV_PROG) */
int  simd_prog_run(uint32_t timeout_us);                /* start + wait                */
/* v2.4: several programs in IMEM, each started at its own address */
int  simd_prog_load_at(int addr, const uint32_t *code, int words);
int  simd_prog_start_at(int entry);
int  simd_prog_run_at(int entry, uint32_t timeout_us);
void simd_prog_abort(void);                             /* stops after the current instruction */
void simd_prog_result(simd_prog_result_t *r);           /* status of the last program  */
const char *simd_exc_name(uint32_t cause);

/* v2.7: events for WAIT, SIGNALs from a running program */
int      simd_hw_minor(void);                          /* HWCFG minor: 5 v2.5, 7 v2.7, 9 v2.9 */
void     simd_event_set(uint32_t mask);                /* add 1 to events in mask      */
void     simd_event_clear(uint32_t mask);              /* clear those event counters   */
uint32_t simd_event_counts(void);                      /* 8 x 4-bit counters           */
uint32_t simd_sig_count(void);                         /* SIGNALs seen since RUN       */
uint32_t simd_sig_flags(void);                         /* SIG_FLAGS bits seen          */
int      simd_wait_signal(uint32_t n, uint32_t timeout_us); /* until n SIGNALs since RUN */

void        simd_get_stats(simd_stats_t *s);
void        simd_reset_stats(void);
const char *simd_strerror(int err);
void        simd_print_irq_ids(void);

#endif
