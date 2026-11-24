/* ==========================================================================
 * test_8x8.c - manual check of the matrix-multiply accelerator (8x8)
 *
 * Use in Vitis 2020.1: empty application, put THIS file and mm_accel.h in
 * src/ (do not also add main.c - only one main() is allowed).
 * Output: USB-UART, 115200 baud.
 *
 *   TEST 1  integer mode : A = 1..64, B = identity  -> C must equal A
 *   TEST 2  integer mode : A, B with negative values -> C = ARM result
 *   TEST 3  Q15 mode     : A = 0.5 * I, B = Q15 ramp -> C = B / 2
 *   TEST 4  bad size     : DIM_M = 12               -> refused (ERR bit)
 *
 * Every step prints what it did, so if something hangs you see where.
 * ========================================================================== */
#include <stdio.h>
#include <stdint.h>
#include "xparameters.h"
#include "xaxidma.h"
#include "xil_cache.h"

/* ctrl_regs base address: taken from xparameters.h if present, otherwise
 * type the address shown in Vivado's Address Editor (ctrl_regs / S_AXI).   */
#if defined(XPAR_CTRL_REGS_BASEADDR)
  #define MM_BASE XPAR_CTRL_REGS_BASEADDR
#elif defined(XPAR_CTRL_REGS_S_AXI_BASEADDR)
  #define MM_BASE XPAR_CTRL_REGS_S_AXI_BASEADDR
#else
  #define MM_BASE 0x43C00000u
#endif
#include "mm_accel.h"

#define SZ       8                    /* 8x8 matrices                     */
#define BYTES    (SZ * SZ * 2)        /* 128 bytes = 8 BRAM rows of 16 B  */
#define TIMEOUT  10000000

/* matrices in DDR, 64-byte aligned for the DMA (no unaligned transfers) */
static int16_t A[SZ * SZ] __attribute__((aligned(64)));
static int16_t B[SZ * SZ] __attribute__((aligned(64)));
static int16_t C[SZ * SZ] __attribute__((aligned(64)));
static int16_t Cref[SZ * SZ];
static XAxiDma dma;

static int16_t sat16(int64_t x)
{
    return x > 32767 ? 32767 : (x < -32768 ? -32768 : (int16_t)x);
}

static void print_matrix(const char *name, const int16_t *m)
{
    printf("  %s =\r\n", name);
    for (int i = 0; i < SZ; i++) {
        printf("    ");
        for (int j = 0; j < SZ; j++) printf("%7d", m[i * SZ + j]);
        printf("\r\n");
    }
}

static void dump_regs(void)
{
    uint32_t st = mm_rd(MM_STATUS);
    printf("    STATUS=0x%02lx (busy=%lu done=%lu sat=%lu err=%lu unload_busy=%lu)\r\n",
           (unsigned long)st, (unsigned long)(st & 1), (unsigned long)((st >> 1) & 1),
           (unsigned long)((st >> 2) & 1), (unsigned long)((st >> 3) & 1),
           (unsigned long)((st >> 4) & 1));
    printf("    LOAD_COUNT=%lu  CYCLES=%lu\r\n",
           (unsigned long)mm_rd(MM_LOAD_COUNT), (unsigned long)mm_rd(MM_CYCLES));
    printf("    DMA MM2S status=0x%08lx  S2MM status=0x%08lx\r\n",
           (unsigned long)XAxiDma_ReadReg(dma.RegBase, XAXIDMA_TX_OFFSET + XAXIDMA_SR_OFFSET),
           (unsigned long)XAxiDma_ReadReg(dma.RegBase, XAXIDMA_RX_OFFSET + XAXIDMA_SR_OFFSET));
}

/* DDR -> Matrix A BRAM (dest 0) or Matrix B BRAM (dest 1), BRAM row 0 */
static int dma_to_bram(int16_t *buf, int dest)
{
    int t = TIMEOUT;
    Xil_DCacheFlushRange((UINTPTR)buf, BYTES);           /* DDR must hold the data */
    mm_wr(MM_LOAD_DEST, dest);
    mm_wr(MM_LOAD_ADDR, 0);                              /* re-arms stream_loader  */
    if (XAxiDma_SimpleTransfer(&dma, (UINTPTR)buf, BYTES, XAXIDMA_DMA_TO_DEVICE) != XST_SUCCESS) {
        printf("    DMA MM2S could not start\r\n");
        return -1;
    }
    while (XAxiDma_Busy(&dma, XAXIDMA_DMA_TO_DEVICE) && --t) ;
    if (t == 0) { printf("    DMA MM2S timeout\r\n"); dump_regs(); return -1; }
    printf("    DMA %c -> BRAM done, LOAD_COUNT = %lu rows (expect %d)\r\n",
           dest ? 'B' : 'A', (unsigned long)mm_rd(MM_LOAD_COUNT), SZ);
    return (mm_rd(MM_LOAD_COUNT) == SZ) ? 0 : -1;
}

/* configure, START, wait for DONE; returns STATUS (or 0xFFFFFFFF on timeout) */
static uint32_t run_accel(uint32_t dim_m, uint32_t options)
{
    uint32_t st;
    int t = TIMEOUT;
    mm_wr(MM_DIM_M, dim_m);
    mm_wr(MM_DIM_N, SZ);
    mm_wr(MM_DIM_K, SZ);
    mm_wr(MM_A_BASE, 0);
    mm_wr(MM_B_BASE, 0);
    mm_wr(MM_C_BASE, 0);
    mm_wr(MM_OPTIONS, options);
    mm_wr(MM_IRQ_STAT, 1);                               /* clear old pending flag */
    mm_wr(MM_CTRL, 1);                                   /* START                  */
    do { st = mm_rd(MM_STATUS); } while (!(st & MM_ST_DONE) && --t);
    if (t == 0) { printf("    accelerator timeout\r\n"); dump_regs(); return 0xFFFFFFFFu; }
    return st;
}

/* Matrix C BRAM row 0.. -> DDR buffer C */
static int bram_to_ddr(void)
{
    int t = TIMEOUT;
    for (int i = 0; i < SZ * SZ; i++) C[i] = 0x7777;     /* marker: shows if nothing arrives */
    Xil_DCacheFlushRange((UINTPTR)C, BYTES);
    if (XAxiDma_SimpleTransfer(&dma, (UINTPTR)C, BYTES, XAXIDMA_DEVICE_TO_DMA) != XST_SUCCESS) {
        printf("    DMA S2MM could not start\r\n");
        return -1;
    }
    mm_wr(MM_UNLOAD_ADDR, 0);
    mm_wr(MM_UNLOAD_ROWS, SZ);                           /* starts the C stream    */
    while (XAxiDma_Busy(&dma, XAXIDMA_DEVICE_TO_DMA) && --t) ;
    if (t == 0) { printf("    DMA S2MM timeout\r\n"); dump_regs(); return -1; }
    Xil_DCacheInvalidateRange((UINTPTR)C, BYTES);        /* read what the DMA wrote */
    printf("    DMA BRAM -> C done\r\n");
    return 0;
}

/* same maths as the hardware, on the ARM */
static void reference(int q15)
{
    for (int i = 0; i < SZ; i++)
        for (int j = 0; j < SZ; j++) {
            int64_t acc = 0;
            for (int k = 0; k < SZ; k++) acc += (int32_t)A[i * SZ + k] * B[k * SZ + j];
            if (q15) acc = (acc + 16384) >> 15;
            Cref[i * SZ + j] = sat16(acc);
        }
}

static int run_test(const char *title, int q15)
{
    uint32_t st;
    int bad = 0;
    printf("\r\n%s\r\n", title);
    print_matrix("A (in DDR)", A);
    print_matrix("B (in DDR)", B);

    if (dma_to_bram(A, 0) || dma_to_bram(B, 1)) return 0;
    st = run_accel(SZ, q15 ? MM_OPT_Q15 : 0);
    if (st == 0xFFFFFFFFu) return 0;
    if (st & MM_ST_ERR) { printf("    accelerator reported ERR\r\n"); return 0; }
    printf("    multiply done in %lu clock cycles (saturation: %s)\r\n",
           (unsigned long)mm_rd(MM_CYCLES), (st & MM_ST_SAT) ? "yes" : "no");
    if (bram_to_ddr()) return 0;

    reference(q15);
    print_matrix("C from hardware (in DDR)", C);
    print_matrix("C expected (ARM)", Cref);
    for (int i = 0; i < SZ * SZ; i++)
        if (C[i] != Cref[i]) {
            if (bad < 8) printf("    MISMATCH C[%d][%d]: hw %d, expected %d\r\n",
                                i / SZ, i % SZ, C[i], Cref[i]);
            bad++;
        }
    printf("  => %s (%d of %d values wrong)\r\n", bad ? "FAIL" : "PASS", bad, SZ * SZ);
    return bad == 0;
}

int main(void)
{
    XAxiDma_Config *cfg;
    uint32_t info, st;
    int pass = 0, total = 0, t;

    printf("\r\n===== matrix accelerator manual test (8x8) =====\r\n");
    printf("ctrl_regs base address: 0x%08lx\r\n", (unsigned long)MM_BASE);
    info = mm_rd(MM_INFO);
    printf("INFO register = 0x%08lx (expect 0x4d080200)\r\n", (unsigned long)info);
    if (info != 0x4D080200u) {
        printf("ERROR: wrong base address or FPGA not programmed.\r\n");
        printf("       Check Vivado Address Editor -> ctrl_regs, set MM_BASE.\r\n");
        return 1;
    }

#ifdef XPAR_AXIDMA_0_DEVICE_ID
    cfg = XAxiDma_LookupConfig(XPAR_AXIDMA_0_DEVICE_ID);
#else
    cfg = XAxiDma_LookupConfig(XPAR_AXI_DMA_0_BASEADDR);
#endif
    if (!cfg || XAxiDma_CfgInitialize(&dma, cfg) != XST_SUCCESS) { printf("ERROR: DMA init\r\n"); return 1; }
    if (XAxiDma_HasSg(&dma)) { printf("ERROR: DMA built in SG mode\r\n"); return 1; }
    XAxiDma_Reset(&dma);
    t = TIMEOUT;
    while (!XAxiDma_ResetIsDone(&dma) && --t) ;
    XAxiDma_IntrDisable(&dma, XAXIDMA_IRQ_ALL_MASK, XAXIDMA_DMA_TO_DEVICE);
    XAxiDma_IntrDisable(&dma, XAXIDMA_IRQ_ALL_MASK, XAXIDMA_DEVICE_TO_DMA);
    printf("DMA ready. Buffers in DDR: A @ 0x%08lx  B @ 0x%08lx  C @ 0x%08lx\r\n",
           (unsigned long)(UINTPTR)A, (unsigned long)(UINTPTR)B, (unsigned long)(UINTPTR)C);

    /* ---------------- TEST 1: C = A * I = A */
    for (int i = 0; i < SZ; i++)
        for (int j = 0; j < SZ; j++) {
            A[i * SZ + j] = (int16_t)(i * SZ + j + 1);           /* 1 .. 64  */
            B[i * SZ + j] = (int16_t)(i == j ? 1 : 0);           /* identity */
        }
    total++;  pass += run_test("TEST 1: integer mode, A = 1..64, B = identity (expect C = A)", 0);

    /* ---------------- TEST 2: signed integers */
    for (int i = 0; i < SZ; i++)
        for (int j = 0; j < SZ; j++) {
            A[i * SZ + j] = (int16_t)((i - j) * 3);              /* -21 .. 21 */
            B[i * SZ + j] = (int16_t)((i + 1) * (j % 2 ? -5 : 4));
        }
    total++;  pass += run_test("TEST 2: integer mode, negative values (expect C = ARM result)", 0);

    /* ---------------- TEST 3: Q15, 0.5 * I times a ramp = ramp / 2 */
    for (int i = 0; i < SZ; i++)
        for (int j = 0; j < SZ; j++) {
            A[i * SZ + j] = (int16_t)(i == j ? 16384 : 0);       /* 0.5 on the diagonal */
            B[i * SZ + j] = (int16_t)((i * SZ + j) * 512 - 16384); /* -0.5 .. +0.48     */
        }
    total++;  pass += run_test("TEST 3: Q15 mode, A = 0.5 * I (expect C = B / 2)", 1);

    /* ---------------- TEST 4: illegal size must be refused */
    printf("\r\nTEST 4: DIM_M = 12 (not a multiple of 8) must be refused\r\n");
    st = run_accel(12, 0);
    total++;
    if (st != 0xFFFFFFFFu && (st & MM_ST_ERR)) {
        printf("  STATUS.ERR = 1, START refused\r\n  => PASS\r\n");
        pass++;
    } else {
        printf("  => FAIL (STATUS = 0x%08lx)\r\n", (unsigned long)st);
    }

    printf("\r\n===== %d of %d tests passed =====\r\n", pass, total);
    return 0;
}
