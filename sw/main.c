/* ==========================================================================
 * main.c - Vitis bare-metal test of the matrix-multiply accelerator
 *
 *   C = A * B   (int16 Q15, M x K times K x N, all multiples of 8, <= 64)
 *
 * Flow (all commands from software):
 *   1. A, B in DDR  -> AXI DMA MM2S -> stream_loader -> Matrix A / B BRAM
 *   2. ctrl_regs: DIM_M/N/K, bases, OPTIONS, START   -> poll DONE
 *   3. Matrix C BRAM -> stream_unloader -> AXI DMA S2MM -> DDR
 *   4. compare with the ARM result, print cycles and speed-up
 * ========================================================================== */
#include <stdio.h>
#include <stdint.h>
#include "xparameters.h"
#include "xaxidma.h"
#include "xil_cache.h"
#include "xtime_l.h"
#include "mm_accel.h"

#define M 64
#define N 64
#define K 64

static int16_t A[M * K]    __attribute__((aligned(64)));
static int16_t B[K * N]    __attribute__((aligned(64)));
static int16_t C_hw[M * N] __attribute__((aligned(64)));
static int16_t C_sw[M * N];
static XAxiDma dma;

static int16_t sat16(int64_t x) { return x > 32767 ? 32767 : (x < -32768 ? -32768 : (int16_t)x); }

static void matmul_arm(void)                     /* same maths as the hardware */
{
    for (int i = 0; i < M; i++)
        for (int j = 0; j < N; j++) {
            int64_t acc = 0;
            for (int k = 0; k < K; k++) acc += (int32_t)A[i * K + k] * B[k * N + j];
            C_sw[i * N + j] = sat16((acc + 16384) >> 15);
        }
}

static int dma_to_bram(const int16_t *src, int bytes, int dest, int row)
{
    mm_wr(MM_LOAD_DEST, dest);
    mm_wr(MM_LOAD_ADDR, row);                    /* arms the stream loader */
    if (XAxiDma_SimpleTransfer(&dma, (UINTPTR)src, bytes, XAXIDMA_DMA_TO_DEVICE) != XST_SUCCESS)
        return -1;
    while (XAxiDma_Busy(&dma, XAXIDMA_DMA_TO_DEVICE)) ;
    return (int)mm_rd(MM_LOAD_COUNT) == bytes / 16 ? 0 : -2;
}

int main(void)
{
    XAxiDma_Config *cfg;
    XTime t0, t1, t2;
    uint32_t st, cycles;
    int errors = 0;

    printf("\r\n== matrix-multiply accelerator  %dx%d * %dx%d ==\r\n", M, K, K, N);
#ifdef XPAR_AXIDMA_0_DEVICE_ID
    cfg = XAxiDma_LookupConfig(XPAR_AXIDMA_0_DEVICE_ID);
#else
    cfg = XAxiDma_LookupConfig(XPAR_AXI_DMA_0_BASEADDR);
#endif
    if (!cfg || XAxiDma_CfgInitialize(&dma, cfg) != XST_SUCCESS) { printf("DMA init failed\r\n"); return 1; }
    XAxiDma_IntrDisable(&dma, XAXIDMA_IRQ_ALL_MASK, XAXIDMA_DMA_TO_DEVICE);
    XAxiDma_IntrDisable(&dma, XAXIDMA_IRQ_ALL_MASK, XAXIDMA_DEVICE_TO_DMA);
    printf("INFO register: 0x%08lx (expect 0x4d080200)\r\n", (unsigned long)mm_rd(MM_INFO));

    for (int i = 0; i < M * K; i++) A[i] = (int16_t)((i * 37 % 6001) - 3000);
    for (int i = 0; i < K * N; i++) B[i] = (int16_t)((i * 53 % 6001) - 3000);
    Xil_DCacheFlushRange((UINTPTR)A, sizeof(A));
    Xil_DCacheFlushRange((UINTPTR)B, sizeof(B));
    Xil_DCacheFlushRange((UINTPTR)C_hw, sizeof(C_hw));

    XTime_GetTime(&t0);
    /* 1. DDR -> BRAM */
    if (dma_to_bram(A, sizeof(A), 0, 0) || dma_to_bram(B, sizeof(B), 1, 0)) {
        printf("DMA load failed\r\n");  return 1;
    }
    /* 2. multiply */
    mm_wr(MM_DIM_M, M);  mm_wr(MM_DIM_N, N);  mm_wr(MM_DIM_K, K);
    mm_wr(MM_A_BASE, 0); mm_wr(MM_B_BASE, 0); mm_wr(MM_C_BASE, 0);
    mm_wr(MM_OPTIONS, MM_OPT_Q15);
    mm_wr(MM_CTRL, 1);
    do { st = mm_rd(MM_STATUS); } while (!(st & MM_ST_DONE));
    if (st & MM_ST_ERR) { printf("accelerator refused the configuration\r\n"); return 1; }
    cycles = mm_rd(MM_CYCLES);
    /* 3. BRAM -> DDR : arm the DMA first, then start the stream */
    XAxiDma_SimpleTransfer(&dma, (UINTPTR)C_hw, sizeof(C_hw), XAXIDMA_DEVICE_TO_DMA);
    mm_wr(MM_UNLOAD_ADDR, 0);
    mm_wr(MM_UNLOAD_ROWS, M * N / MM_LANES);
    while (XAxiDma_Busy(&dma, XAXIDMA_DEVICE_TO_DMA)) ;
    XTime_GetTime(&t1);
    Xil_DCacheInvalidateRange((UINTPTR)C_hw, sizeof(C_hw));

    /* 4. reference on the ARM */
    matmul_arm();
    XTime_GetTime(&t2);

    for (int i = 0; i < M * N; i++)
        if (C_hw[i] != C_sw[i]) {
            if (errors < 5) printf("  C[%d][%d] hw %d sw %d\r\n", i / N, i % N, C_hw[i], C_sw[i]);
            errors++;
        }

    printf("result      : %s (%d mismatches)\r\n", errors ? "FAIL" : "PASS", errors);
    printf("PE cycles   : %lu  (%.2f us at 100 MHz, %.1f%% PE use)\r\n", (unsigned long)cycles,
           cycles / 100.0, 100.0 * M * N * K / (64.0 * cycles));
    printf("HW total    : %.2f us  (DMA in + compute + DMA out)\r\n",
           1e6 * (double)(t1 - t0) / COUNTS_PER_SECOND);
    printf("ARM only    : %.2f us\r\n", 1e6 * (double)(t2 - t1) / COUNTS_PER_SECOND);
    printf("saturation  : %s\r\n", (st & MM_ST_SAT) ? "yes" : "no");
    return 0;
}
