# Matrix-multiply accelerator, version 2 (Zybo, Zynq-7010)

Version 2 of the 8×8 matrix-multiply co-processor. Same job as v1, computing
**C = A · B** on 64 DSP multipliers with every command from Vitis software,
but rebuilt for speed and simplicity.

| | v1 | **v2** |
|---|---|---|
| PE dataflow | Cannon: LUTRAM ping/pong, pre-skew, A right / B down | **Outer product**: one column of A and one row of B per clock, straight from BRAM |
| Getting A in column order | LUTRAM write wiring | **Double-buffered 8×8 transpose** (`transpose_feed`), or none when A is stored transposed (TA) |
| Reading results out | array waits ~11 clocks per tile | **Shadow registers**: read out while the next tile computes |
| DMA | 1 DMA on HP0 for A, B and C | **2 DMAs**: A and C on HP0, B on HP2, so A and B load at the same time |
| BRAM ping/pong | possible | used: load next / unload previous while computing (`sw/main.c` part 2) |
| Clock | 100 MHz | **125 MHz** (write-back pipelined into 3 stages) |
| 64×64×64 compute | 4,813 cycles, 85% PE use | **4,123 cycles, 99.3% PE use** (simulation) |

v1 (Cannon dataflow, one DMA, 100 MHz), tested on the board, is kept as the Git tag [`v1`](../../tree/v1).

> **Final version: v2.8.** Approach, all final results (simulation, implementation, board), how to reproduce, and the branch plan: **[`FINAL.md`](FINAL.md)**.
>
> **Status:** **v2.8** = **v2.5** (vector instructions on PE row 0, no extra DSPs) + **v2.7** (`LOOP`, `WAIT`, `SIGNAL`, ping/pong `PP`, DMA-load events) + **`VSHIFT`** (shifted copies on chip), on top of v2.4 (`MOV`), v2.2 (program mode), v2.1 (interrupt driver) and v2. All 8 simulation testbenches pass, timing is met at 125 MHz (WNS +0.133 ns) and every board test passes (see Board results). **Block-LMS now runs 1.9x faster than the ARM alone (5.59 vs 10.59 us per block), bit-exact.** **Second application, software only: adaptive beamforming** ([`sw/bf`](sw/bf/README.md): complex Block-LMS, 8 antennas, up to 8 beams learned at once on the same v2.8 bitstream). It is **tested on the board: 7 cases, all bit-exact; 8 beams run 20.4x faster than the ARM (6.89 vs 140.8 us per block)**, every beam reaching +28.3 to +28.8 dB SINR. RTL test 20 passes in simulation, and the PC model of the accelerator ([`sw/host`](sw/host/README.md)) matches the board. Hardware: [`hw/mm_system_v28.xsa`](hw/mm_system_v28.xsa) (current; bitstream alone: [`hw/mm_system_v28.bit`](hw/mm_system_v28.bit)), [`hw/mm_system_v25.xsa`](hw/mm_system_v25.xsa) (v2.5), [`hw/mm_system.xsa`](hw/mm_system.xsa) (v2.2).
>
> **History:** the final line started from `dev` at 8d15d8b (v2.4) to try the PE-row-0 vector lanes (branch `v2.5-pe-row`); v2.7 was then brought over from `dev` (419b009). `dev` also has a different v2.5 (a separate 8-DSP vector unit), which is not part of the final design (see [`FINAL.md`](FINAL.md#7-branch-plan)).

## Current state (v2.8): who does what, bottleneck, goals

### Hardware / software split

**Matrix multiply (64x64x64, 34x faster than the ARM)**

| Work | Hardware | Software (ARM) |
|---|---|---|
| Load A and B | 2 DMAs (HP0, HP2) | starts the DMAs |
| Transpose, multiply, accumulate, round | 64 PEs, 99% busy | - |
| Unload C | DMA | starts it |

**Block-LMS (5.59 us per block, 1.9x faster than the ARM, bit-exact)**

| Work | Hardware | Software (ARM) |
|---|---|---|
| Prepare the new samples (136 values per block) | - | copies them (small) |
| Send them to the accelerator | DMA, overlapped with compute (ping/pong) | starts the DMA |
| Wait until the data has arrived | `WAIT` | - |
| Build the data matrix (8 shifted copies) | `VSHIFT` | - |
| Error r, gradient g, weight update | `MMUL` + `MOV` | - |
| Next block (100 blocks) | `LOOP` | - |
| "This half is free" | `SIGNAL` | refills that half |
| Read the final weights | DMA | once, at the end |

Chip resources: 64 DSP48 (80%), 13,611 LUTs (77%), 19.5 BRAM tiles, 125 MHz with +0.133 ns slack.

### Bottleneck now: the PL itself

For the first time the ARM and the DMA are not the limit. One LMS block is
**689 PL cycles (5.5 us)**; split (estimated from the measured instruction
times):

| Part | Cycles (approx.) | Share |
|---|---|---|
| 9 x `VSHIFT` (data matrix) | ~180 | 26% |
| `MMUL` r, `MMUL` g, update `MMUL`, 5 `MOV`s | ~470 | 69% |
| `LOOP`, `WAIT`, `SIGNAL`, `CFG` | ~40 | 5% |

Why: one filter with 8 taps has a single weight column, but the multiplies
work on 8 columns (w padded to 8), so **7 of the 8 PE columns compute zeros**;
and every instruction has about 10 cycles of fetch / decode / check overhead
on these small blocks.

Next improvements:
1. **8 channels at once** (8 antennas / 8 filters): the 8 columns carry 8
   weight vectors, about 8x more LMS work in nearly the same cycles; this is
   what RF beamforming needs.
2. **LMS in natural form with the vector lanes** (`VSUB`, `VAXPY` instead of the
   padded `MMUL`s and `MOV`s): fewer instructions per block.
3. **Fewer, larger instructions**, e.g. one `VSHIFT` writing all 8 taps
   (~180 -> ~70 cycles).

### Goals

| Goal | Status |
|---|---|
| Matrix-multiply accelerator much faster than the ARM | done: 34x (64^3 in 59.4 us) |
| Timing closure, higher clock | done: 125 MHz, met in every version |
| 2 DMAs, BRAM ping/pong, outer-product array | done |
| Own ISA / program mode in hardware | done: 14 instructions |
| Vector operations without extra DSPs | done: PE row 0 as 8 lanes |
| Variable vector length (64, 256, ...) | done: size from `CFG`, up to 4096 values |
| LMS on Python/MATLAB data, bit-exact | done: all four flows |
| **LMS faster than the ARM** | **done: 1.9x** (4-6x slower before v2.8) |
| Control in hardware, the ARM only feeds data | done: one start for all blocks |
| Second application: adaptive beamforming, all 8 PE columns used (8 beams) | **done, tested on the board: 20.4x faster than the ARM with 8 beams**, bit-exact (7 cases); RTL test 20 passes |
| Multi-channel / natural-form LMS, `MTRANS`, `ACC` | next |
| RF demo with real RF samples, final report | demo flow ready (`sw/bf`: MATLAB/SDR import, plots); report open |
| One agreed version on `main` | done: final v2.8 is on `main` (see [`FINAL.md`](FINAL.md#7-branch-plan)) |

## Data path

```
 DDR --HP0--> AXI DMA 0 --MM2S--> stream_loader_a --> Matrix A BRAM --+
 DDR --HP2--> AXI DMA 1 --MM2S--> stream_loader_b --> Matrix B BRAM --+
                                                                     | port B, 1 row of A + 1 row of B per clock
 ctrl_regs (AXI-Lite) --start/sizes--> sequencer --------------------+
                                          |
                                          v
                         transpose_feed: 8 A rows -> 8 A columns (double buffer),
                                         B rows and control delayed to match
                                          |  a_vec (8 values) + b_vec (8 values) per clock
                                          v
                         pe_array_8x8: PE(i,j) += a_vec[i] * b_vec[j]   (64 DSP48)
                                       shadow registers <- 64 results in one clock
                                          |  1 row per clock, while the next tile computes
                                          v
                         write_back (3 stages: register, round/shift, saturate)
                                          v
 DDR <--HP0-- AXI DMA 0 <--S2MM-- stream_unloader <-- Matrix C BRAM
```

### Why no LUTRAM is needed any more
Cannon has to give all 64 PEs 64 *different* A values and 64 *different* B values
at the start of a tile (128 values), and a BRAM delivers only 8 per clock, hence
LUTRAM. The outer product **broadcasts**: each A value goes to the 8 PEs of one
row, each B value to the 8 PEs of one column. So 8 + 8 = 16 values per clock,
exactly one 128-bit row from each BRAM, keep all 64 PEs busy.

### The transpose costs no speed
The outer product needs a **column** of A, but BRAM stores rows. `transpose_feed`
writes 8 rows of an 8×8 block into one register bank while it reads columns
from the other bank. In steady state it delivers one column per clock; the only
cost is about 8 clocks of delay at the start of a multiply. With the TA option
(A stored transposed) the rows go straight through.

## Blocks in the block design

| Block | Source | What it does |
|---|---|---|
| `processing_system7_0` | Xilinx IP | ARM, DDR, FCLK0 = **125 MHz**, GP0 + **HP0 + HP2** |
| `axi_dma_0` | Xilinx IP | A into the PL (MM2S) and C back to DDR (S2MM), on HP0 |
| `axi_dma_1` | Xilinx IP | B into the PL (MM2S only), on HP2 |
| `ps7_0_axi_periph`, `axi_smc`, `axi_smc_1` | Xilinx IP | control interconnect (GP0); one SmartConnect per HP port |
| `bram_matrix_a/b/c` | Xilinx IP | 512 × 128-bit true-dual-port BRAM each |
| `rst_ps7_0_125M`, `irq_concat` | Xilinx IP | reset, 4 interrupts |
| `prog_ctrl` (v2.2) | `rtl/mm_prog_ctrl.v` | PC, 64-word instruction memory, decoder, exceptions; drives the sequencer and the vector_unit; v2.7: 4-level loop stack, 8 event counters for `WAIT`, `SIGNAL`, ping/pong operands |
| `vector_unit` (v2.4, v2.5) | `rtl/mm_vector_unit.v` | `MOV`: copies BRAM rows between Matrix A, B and C inside the PL, one 128-bit row per clock; v2.5: reads one x and one y row per clock, drives PE row 0 as 8 lanes, rounds / saturates and writes the result row |
| `ctrl_regs` | `rtl/mm_axil_regs.v` | registers, size checks, cycle counter, IRQ; reports clock and version (`HWCFG`) |
| `stream_loader_a`, `stream_loader_b` | `rtl/mm_axis_loader.v` | one DMA stream into one BRAM each; v2.7: `load_done` at the end of each transfer (`WAIT` events 6 / 7) |
| `sequencer` | `rtl/mm_tile_ctrl.v` | tiling, one A + one B BRAM read per clock, shadow read-out; v2.4: lends port B of A / B to the vector_unit |
| `transpose_feed` | `rtl/mm_transpose_feed.v` | A rows → A columns (double buffer), B and control aligned |
| `pe_array_8x8` | `rtl/mm_pe_array.v`, `rtl/mm_pe.v` | 64 multiply-accumulate PEs (DSP48) + shadow registers; v2.5: row 0 doubles as 8 vector lanes (A·B + C) |
| `write_back` | `rtl/mm_writeback.v` | 3-stage: register, round + shift 15, saturate → BRAM C; v2.4: lends port A of C to the vector_unit |
| `stream_unloader` | `rtl/mm_axis_unloader.v` | Matrix C BRAM → DMA 0 stream |

Fixed addresses: `ctrl_regs` **0x43C00000**, DMA 0 **0x40400000**, DMA 1 **0x40410000**.

## Register map (changes from v1 in bold)

| Offset | Name | Access | Meaning |
|---|---|---|---|
| 0x00 | CTRL | W | bit0 START |
| 0x04 | STATUS | R | bit0 BUSY, 1 DONE, 2 SAT, 3 ERR, 4 UNLOAD_BUSY |
| 0x08 / 0x0C | IRQ_EN / IRQ_STAT | RW / W1C | interrupt enable / pending |
| 0x10–0x18 | DIM_M, DIM_N, DIM_K | RW | sizes, multiples of 8, at most 255 |
| 0x1C–0x24 | A_BASE, B_BASE, C_BASE | RW | first BRAM row of each matrix |
| 0x28 | OPTIONS | RW | bit0 Q15, bit1 TA (A stored as Aᵀ) |
| **0x2C** | **LOAD_B_ADDR** | RW | first Matrix B row for the next DMA 1 stream (re-arms) |
| **0x30** | **LOAD_A_ADDR** | RW | first Matrix A row for the next DMA 0 stream (re-arms) |
| **0x34** | **LOAD_A_COUNT** | R | rows received by the A loader |
| 0x38 / 0x3C | UNLOAD_ADDR / UNLOAD_ROWS | RW | C rows to send; writing ROWS starts it |
| 0x40 | CYCLES | R | clock cycles of the last multiply |
| 0x44 | INFO | R | 0x4D080200 |
| **0x48** | **LOAD_B_COUNT** | R | rows received by the B loader |
| **0x4C** | **HWCFG** | R | {clock MHz, version 2, minor} = 0x007D0207 on v2.7 (minor 5 on v2.5, 4 on v2.4, 0 on v2 / v2.2); the minor is a feature level: 7 includes the v2.5 lanes |

`LOAD_DEST` from v1 is gone: each matrix has its own DMA and loader.

## Software (`sw/`)
All programs drive the two DMAs through their registers (small helpers in
`mm_accel.h`), so they work with any Vitis BSP; no `XAxiDma` driver needed.

| File | What it does |
|---|---|
| `mm_accel.h` | register map, DMA helpers, `mm_clk_mhz()` |
| `test_8x8.c` | 4 small tests with printed matrices (start here) |
| `main.c` | timing of each step for 64×64×64 (1 vs 2 DMAs, compute, unload) and 8 jobs with / without ping/pong overlap |
| `lms/lms_test.c`, `lms/gen_lms_data.py` | Block-LMS on the accelerator, checked bit-exact against ARM and Python |
| `simd_drv.c`, `simd_drv.h` | **v2.1** interrupt-driven driver: GIC set-up, 4 PL interrupts (done, load A, load B, unload), non-blocking start + `simd_wait()`, error codes |
| `test_irq.c` | **v2.1** board test of the driver: 8×8, 64³ bit-exact, refused size via interrupt, interrupt latency, ARM work overlapped with the hardware |
| `simd_isa.h` | **v2.2** instruction encoding: opcodes, flags, `I_CFG`, `I_MMUL`, `I_END`, exception causes; `I_MOV` (v2.4), `I_SETS` / `I_VADD` / `I_VSUB` / `I_VMUL` / `I_VAXPY` (v2.5), `I_LOOP` / `I_WAIT` / `I_SIGNAL` / `F_PP` (v2.7) |
| `test_prog.c` | **v2.2 / v2.4 / v2.7** board test: programs, 3 MMULs with one interrupt, every exception incl. ABORT, program vs register mode; v2.4: `MOV` chains, six directions, `MOV` exceptions, two resident programs; v2.7: loops, nested loops, an 8-chunk stream with `WAIT` / ping/pong / `SIGNAL`, `WAIT` on an ARM event, loop and timeout exceptions, an 8-chunk stream through `VADD` with `PP` on the vector lanes (newer parts skipped on older bitstreams) |
| `test_vec.c` | **v2.5** board test: `VADD`, `VSUB`, `VMUL`, `VAXPY` on 512 and 4096 values, bit-exact vs the ARM, cycles and times (runs on v2.5 and v2.7 bitstreams) |
| `lms/lms_prog.c` | Block-LMS four ways, all bit-exact with the ARM and Python: (a) v2 flow, (b) **v2.4** one program per block (`MOV` keeps r, g, w in the PL), (c) **v2.7** all blocks from ONE `RUN`, Xaug streamed into the free BRAM half, (d) **v2.8** Xaug built on chip with `VSHIFT`; time per block compared |
| `bf/bf_prog.c`, `bf/gen_bf_data.py`, `bf/plot_bf.py` | **adaptive beamforming** (v2.8 bitstream): complex Block-LMS for 8 antennas and up to 8 beams at once, one program per block and a one-RUN stream, bit-exact against the ARM and Python; scene generator / MATLAB-SDR import and plots (learning curve, beam patterns, constellations). See [`sw/bf/README.md`](sw/bf/README.md) |
| `host/simd_host.c`, `host/include/` | the accelerator as a C model on a PC (instruction level, from the RTL): runs the board programs unchanged with gcc; checked against the board results of `lms_prog.c`, `test_vec.c`, `test_prog.c`. See [`sw/host/README.md`](sw/host/README.md) |

Use one `.c` file with a `main()` per Vitis application. Build with **-O2** for
fair ARM timings (the Debug default -O0 makes the ARM about 7× slower).

## Program mode (v2.2, v2.4, v2.5, v2.7, v2.8)

The ARM writes a program into the instruction memory and starts it once;
`prog_ctrl` fetches, decodes and runs it and raises **one** interrupt at
`END` (or on a fault). Register mode (v2) still works when no program runs.

```
 31    28 27    24 23      16 15       8 7        0
+--------+--------+----------+----------+----------+
|  OPC   | FLAGS  |    RD    |   RS1    |   RS2    |    memory operand = {MEM[1:0], SLOT[5:0]}
+--------+--------+----------+----------+----------+    MEM 0 A, 1 B, 2 C; SLOT = BRAM row / 8
```

| Opc | Instruction | Since | Meaning |
|---|---|---|---|
| 0 | `TRAP` | v2.2 | illegal instruction; empty memory is all zero, so it traps |
| 1 | `END` | v2.2 | stop, PROG_STATUS.DONE, interrupt |
| 2 | `CFG m, n, k` | v2.2 | sizes for the next multiplies |
| 3 | `SETS s` | **v2.5** | scalar s = {RS1, RS2} (16 bit) for `VAXPY` |
| 4 | `MOV dst, src, slots` | **v2.4** | copy `slots` × 8 rows from one memory to another (A, B, C; not the same one), inside the PL; FLAGS bit3 PP (v2.7) |
| 5 | `VADD d, x, y` | **v2.5** | d = x + y, element-wise on the M × N block set by `CFG` (M·N/8 rows); FLAGS bit3 PP (v2.7) |
| 6 | `VSUB d, x, y` | **v2.5** | d = x − y; FLAGS bit3 PP (v2.7) |
| 7 | `VMUL d, x, y` | **v2.5** | d = x · y; FLAGS bit0 Q15 (round, shift 15), bit3 PP (v2.7) |
| 8 | `VAXPY d, x, y` | **v2.5** | d = s · x + y; FLAGS bit0 Q15, bit3 PP (v2.7) |
| 10 | `MMUL c, a, b` | v2.2 | C = A · B; FLAGS bit0 Q15, bit1 TA, bit3 PP (v2.7); bit2 ACC reserved |
| 12 | `LOOP count, end` | **v2.7** | repeat the following instructions up to address `end`, `count` times (1–255); 4 levels; FLAGS bits 2:0 = ping/pong memories (A, B, C) |
| 13 | `WAIT ev, timeout` | **v2.7** | wait until event `ev` (0–7) has a count, take one; timeout in units of 1024 clocks, 0 = forever |
| 14 | `SIGNAL n` | **v2.7** | set SIG_FLAGS bit `n`, count SIG_COUNT, interrupt the ARM, keep running |
| 9 | `VSHIFT d, s, k` | **v2.8** | d = s shifted by k values (0..255) on the M x N block set by `CFG`: row i of d = values 8i+k .. 8i+k+7 of s read as one long vector; s and d in different memories (as `MOV`); FLAGS bit3 PP; 1 row per clock |
| 11, 15 | `MTRANS` | planned | illegal-instruction fault for now |

| Register | Offset | Meaning |
|---|---|---|
| PROG_CTRL | 0x50 | W: bit0 RUN (from PROG_ENTRY), bit1 ABORT |
| PROG_STATUS | 0x54 | bit0 RUNNING, bit1 DONE, bit2 FAULT, bit3 SAT; v2.7: bit4 WAITING, bits 7:5 loop depth |
| PROG_PC / EXC_CAUSE / EXC_PC | 0x58 / 0x5C / 0x60 | program counter, exception cause, faulting address |
| IMEM_DEPTH | 0x64 | 64 (reads 0 on v2) |
| PROG_ENTRY | 0x68 | **v2.4**: first instruction of RUN, so several programs can stay in IMEM |
| EVENT | 0x6C | **v2.7**: W bits 7:0 add 1 to events 0–7, bits 15:8 clear them; R = 8 × 4-bit counters. Events 6 / 7 also count finished DMA loads into A / B |
| SIG_FLAGS / SIG_COUNT | 0x70 / 0x74 | **v2.7**: bit n set by `SIGNAL n` (W1C) / `SIGNAL`s since RUN |
| IMEM[i] | 0x400 + 4·i | instruction words (writes ignored while running) |

| EXC_CAUSE | Name | When |
|---|---|---|
| 1 | ILLEGAL | `TRAP` or an opcode not implemented yet |
| 2 | OPERAND | operand in the wrong memory, reserved flag set, `CFG` / `MOV` / `SETS` with flags, `MOV` with source = destination, vector op with x and y in the same memory, `VADD`/`VSUB` with the Q15 flag |
| 3 | SIZE | M/N/K zero or not a multiple of 8, a matrix or vector block does not fit from its slot, `MOV` of 0 slots or past the end |
| 4 | PC | ran past the last word without `END`, or PROG_ENTRY beyond the memory |
| 5 | ABORT | PROG_CTRL.ABORT; taken after the current instruction (at once in a `WAIT`), EXC_PC = next one |
| 6 | LOOP | **v2.7**: a fifth nested `LOOP`, or an inner loop that ends after its outer loop |
| 7 | TIMEOUT | **v2.7**: `WAIT` timed out |

Each instruction runs through FETCH → DECODE → (size check, 2 clocks) →
ISSUE → WAIT → NEXT, about 7 clocks of overhead per `MMUL`. NEXT jumps back
to the loop start, leaves a finished loop, or steps the PC.

**`MOV` (v2.4)** runs in the new `vector_unit` on the *compute-side* BRAM
ports (port B of A and B, lent by the sequencer; port A of C, lent by
`write_back`). The matrix engine is idle while a `MOV` runs, and the DMA-side
ports stay free, so streaming to and from DDR is not disturbed. One 128-bit
row per clock: `n` rows take `n + 4` clocks plus about 3 clocks of decode.
A result in C becomes the next operand without the C → DDR → B round trip:

```
CFG  16, 16, 16
MMUL Q15  C[0]   = A[0] * B[0]       ; C1 = A * B
MOV  B[256] <- C[0], 4 slots         ; C1 -> Matrix B, inside the PL
MMUL Q15  C[64]  = A[0] * B[256]     ; C2 = A * C1
END                                  ; one interrupt
```

**Streaming (v2.7).** `LOOP`, `WAIT`, `SIGNAL` and the `PP` flag let one
`RUN` process a whole stream while the DMA fills the other half of a BRAM.
On every second pass of a loop, an operand of an instruction with `PP` moves
to the other half (row + 256) if its memory is in the loop's ping/pong mask.
`PP` works on `MMUL`, `MOV` and the vector instructions, so the lanes on PE
row 0 can work on streamed data too. The loaders count every finished DMA
transfer as event 6 (A) or 7 (B), so a `WAIT` continues as soon as its data
has arrived. Events are counters: two transfers that finish before the
`WAIT` are both counted. Block-LMS as one program (`sw/lms/lms_prog.c`,
flow c, P = 8, L = 64):

```
LOOP 100 blocks, ping/pong A
  WAIT  event 6 (Xaug in A)          ; DMA finished this block's samples
  CFG   64, 8, 16
  MMUL  Q15 TA  C[0]   = A[0|256]ᵀ · B[0]      ; r = y − d
  MOV   B[16]  <- C[0]                         ; r -> B
  CFG   8, 8, 64
  MMUL  Q15     C[256] = A[0|256] · B[16]      ; g = X r
  SIGNAL 0                           ; this A half is free: ARM loads block b+2
  MOV   B[96]  <- C[256]                       ; g -> B
  CFG   8, 8, 24
  MMUL  Q15     C[384] = A[488] · B[80]        ; w = w − μg (matrix form)
  MOV   B[0]  <- C[384];  MOV B[80] <- C[384];  MOV B[88] <- C[384]
END                                  ; one interrupt for all 100 blocks
```
The ARM loads block 0, starts the program, loads block 1 into the other half,
and after each `SIGNAL` builds and loads the next block. It reads w once at
the end.

## Vector lanes on PE row 0 (v2.5)

`VADD`, `VSUB`, `VMUL` and `VAXPY` run on the **8 PEs of row 0** of the existing
8×8 array, used as 8 vector lanes: **no extra DSPs** (still 64 of 80). During a
vector instruction the sequencer is idle, so rows 1–7 do nothing; in `MMUL` the
array works exactly as before.

```
 BRAM x row (8 values) --+                                  +--> round / saturate --> any of A, B, C
 BRAM y row (8 values) --+--> vector_unit --> PE(0,0..7) ---+         (one row per clock)
                                  A*B + C in each DSP48
```

| Instruction | DSP input A | B | C | Result |
|---|---|---|---|---|
| `VADD` | x | 1 | y | x + y (exact) |
| `VSUB` | x | 1 | −y | x − y (exact) |
| `VMUL` | x | y | 0 | x · y (Q15: round, shift 15) |
| `VAXPY` | x | s | y (×2¹⁵ in Q15) | s · x + y |

- **How row 0 is switched:** a select in front of the DSP input registers of row 0
  (`vmode`); the C input and the lane mode are new in `mm_pe.v` and tied off for
  rows 1–7, so their logic is removed by synthesis.
- **Data path:** `vector_unit` reads one row of x and one of y per clock (they
  must be in different memories), sends them to row 0, takes the 8 results
  (`lane_res`), rounds and saturates them and writes one row to the destination.
- **Speed (simulation):** 64 rows (512 values) in **83 cycles**; when the
  destination shares a memory with x or y, the port is shared and it takes 139.
- **LMS in its natural form:** `MMUL` (y = Xᵀw) → `VSUB` (e = d − y) → `MMUL`
  (g = X·e) → `VAXPY` (w = w + μ·g).
- **In a stream (v2.7):** with `PP` the lanes follow the ping/pong halves like
  `MMUL` and `MOV`, e.g. `LOOP n (ping/pong A, C) { WAIT; VADD PP C[0] = A[0] + B[0]; SIGNAL }`
  (`tb_mm_prog_system` test 18, `sw/test_prog.c` TEST 16).

## Shifted copies on chip: `VSHIFT` (v2.8)

FIR and LMS filters need the input x as P shifted copies (one per tap): the
data matrix X with X[k][j] = x(n0 - k + j). Before v2.8 the ARM built it in
DDR (P + 8 copies of 64 values = 2 KB per block) and sent it by DMA. That cost
**12.4 us + 9.3 us per block**, while the hardware needed 3.7 us.

`VSHIFT d, s, k` builds one copy in the PL from the raw samples:

```
 source rows   [x0 x1 x2 x3 x4 x5 x6 x7][x8 x9 ...]
 VSHIFT k = 3  [x3 x4 x5 x6 x7 x8 x9 x10][x11 ...]    row i = values 8i+3 .. 8i+10
```

- **Hardware:** the `MOV` engine in `vector_unit` with a lane shift. It keeps
  the previous source row in a register and writes lanes k..7 of that row and
  lanes 0..k-1 of the next one, so it is still **one row per clock** (n rows
  read n+1 rows). Shifts of 8 or more add k/8 to the source row in
  `prog_ctrl`. No DSPs; the extra logic is an 8-to-1 lane mux on 128 bits.
- **Checks:** source and destination in different memories, not the scalar
  memory, no flags except PP, the block (plus one row) must fit.
- **LMS (flow d in `sw/lms/lms_prog.c`):** per block the ARM sends only
  `[d (64) | x(n0-8 .. n0+63) (72)]` = 136 values (272 bytes instead of
  2,048) into Matrix B rows 104 / 360 (ping / pong). The program
  (25 words, one `LOOP` over all blocks) does `WAIT`, 9 `VSHIFT`s (d and the
  8 taps into Matrix A), `SIGNAL` (the ARM may refill that half), then the
  same `MMUL` / `MOV` steps as before. The zero rows of Xaug are written once.

## Build and run
Vivado / Vitis 2020.1, board files in `boards/` (original Zybo by default; for a
Zybo Z7-10 run `set mm_board zybo-z7-10` first), jumper JP5 on JTAG. Clone to a
short path **without spaces** (for example `C:/SIMD-Processor`), then in the
Vivado Tcl console:

```tcl
source C:/SIMD-Processor/scripts/create_mm_project.tcl
source C:/SIMD-Processor/scripts/run_all_tests.tcl
source C:/SIMD-Processor/scripts/build_bitstream.tcl
```
The last one writes `vivado/mm_system.xsa` (bitstream included).
`create_mm_project.tcl` stops if the project folder already exists (it never
overwrites a tested project); to build into another folder, first run
`set mm_proj_dir C:/SIMD-Processor/vivado_new`. The final results of these steps
are in [`results/`](results/) (see [`FINAL.md`](FINAL.md)).
To run the beamforming demo without the Vitis IDE, see [`demo/DEMO_STEPS.md`](demo/DEMO_STEPS.md). In Vitis
create a **new** platform from that file (v2 has a second DMA, so the v1
platform does not fit), an empty application, and add one test program and
`mm_accel.h`.

## Verification (Vivado 2020.1 simulator)

| Testbench | Checks | Result |
|---|---|---|
| `tb_mm_transpose_feed` (new): rows → columns, 5 blocks back to back, TA bypass, alignment | 363 | PASS |
| `tb_mm_pe_array` (new): back-to-back tiles K = 8/16/24/8, shadow read-out during next tile | 256 | PASS |
| `tb_mm_writeback`: rounding, saturation, 3-stage latency | 44 | PASS |
| `tb_mm_axis_loader`: two loaders in parallel, random gaps | 149 | PASS |
| `tb_mm_axis_unloader`: back-pressure | 237 | PASS |
| `tb_mm_axil_regs`: load registers, HWCFG, program-mode registers, refused sizes (v2.4 adds PROG_ENTRY, v2.7 adds EVENT, SIG_FLAGS, SIG_COUNT, PROG_STATUS bits 7:4; HWCFG 0x007D0208 in v2.8) | 76 | PASS |
| `tb_mm_accel_system`: 8³ to 64³, non-square, TA, pong half, saturation, **ping/pong overlap** | 9,199 | PASS |
| `tb_mm_prog_system`: programs, 3 MMULs / one IRQ, all exceptions, ABORT, register mode after programs (v2.2); `MOV` chain, six directions, 512-row `MOV`, `MOV` exceptions, PROG_ENTRY (v2.4); `VADD`/`VSUB`/`VMUL`/`VAXPY` bit-exact, shared-port and in-place, 7 vector exceptions, `MMUL` -> vector -> `MMUL` in one program (v2.5, tests 11-12); loops, nested loops, 4-chunk ping/pong stream with `WAIT` on DMA events, `WAIT` on ARM events, loop / timeout / abort-in-`WAIT` exceptions, `VADD` with `PP` in a stream (v2.7, tests 13-18); `VSHIFT` k = 0..37, 64 rows, `PP`, 5 exceptions (v2.8, test 19); test 20: the beamformer stream of `sw/bf/bf_prog.c`, 8 beams, 3 blocks, bit-exact (1991 cycles) | 14,713 | PASS |

Before the board, programs can also run on the **C model of the accelerator**
(`sw/host`, built from the RTL rules). It reproduces the board results of
`lms_prog.c` (all four flows bit-exact), `test_vec.c` (8/8) and `test_prog.c`
(30/31; the ABORT-mid-program test needs real concurrency). It runs every stream
in two extreme orders (PL ahead of the ARM, ARM ahead of the PL), which catches
ping/pong races.

Cycle counts from the system test:

| M×N×K | v1 cycles | v2 cycles | v2 PE use |
|---|---|---|---|
| 8×8×8 | 32 | 35 | 23% |
| 16×16×16 | 121 | 91 | 70% |
| 24×16×32 | 271 | 219 | 88% |
| 64×64×64 | 4,813 | **4,123** | **99.3%** |

8×8×8 is 3 clocks slower: the start-up delay of the transpose and the deeper
pipeline, which bigger sizes hide. At 125 MHz, 64×64×64 compute takes
**33.0 µs** (v1: 48.1 µs at 100 MHz).

## Board results (original Zybo, measured with `sw/main.c` and `sw/lms/lms_test.c`, -O2)

All tests pass on the board: `test_8x8` 4/4, 64×64×64 0 of 4,096 values wrong,
ping/pong 8 jobs correct, LMS bit-exact with the ARM and Python models.

| | v1 (100 MHz, 1 DMA) | **v2 (125 MHz, 2 DMAs)** | Gain |
|---|---|---|---|
| Load A + B, 64×64 each | one after the other | **10.2 µs** (19.2 µs one after the other) | 1.9× faster loading |
| Compute 64×64×64 | 48.1 µs (4,813 cycles) | **34.8 µs** (4,123 cycles, 99.3% PE use) | 1.38× |
| Unload C, 64×64 | — | 14.3 µs | |
| **Total 64×64×64** (load + compute + unload) | 94.1 µs | **59.4 µs** | **1.59×** |
| ARM alone, 64×64×64 (-O2) | 1,834.6 µs | 2,040.5 µs | |
| **Accelerator vs ARM** | 19.5× | **34.4×** | |
| 8 jobs of 32×32×64, per job, no overlap | — | 20.9 µs | |
| 8 jobs of 32×32×64, per job, **ping/pong overlap** | — | **11.8 µs** (compute alone 8.4 µs) | 1.77× |
| Block LMS P=8, L=64, per block | 66.0 µs | **51.6 µs** (ARM alone 10.2 µs) | 1.28× |

For small problems such as this LMS the ARM is still faster: most of the time is
the ARM starting DMA transfers and writing registers between the three small
multiplies (the PE array itself needs only 2.4 µs per block). Program mode
(v2.2) removes the register writes; the on-chip `MOV` from Matrix C back to A/B
removes the DMA round trips (see Future plan).

### v2.1 and v2.2 on the board (v2.2 bitstream, -O2)

**`sw/test_prog.c` (program mode): 13 passed, 0 failed**

| Test | Result |
|---|---|
| `CFG` + `MMUL` + `END`, 16×16×16 Q15 | PASS |
| 3 `MMUL`s in one program, one interrupt, all bit-exact (358 cycles) | PASS |
| 64×64×64 as a program, bit-exact vs ARM: **4,134 cycles vs 4,123 in register mode (+11)** | PASS |
| Exceptions: illegal opcode, zero word (TRAP), size not a multiple of 8, C does not fit, destination in Matrix A, reserved flag, no `END` (PC overflow) | 7 × PASS |
| ABORT during a 20-multiply program (stops at pc 5 after 4 multiplies) | PASS |
| 8 × 16×16×16: **program 8.72 µs (1 interrupt) vs register mode 28.73 µs (8 interrupts), 3.3× faster** | PASS |
| Register mode still works after programs | PASS |

**`sw/test_irq.c` (interrupt driver): 6 passed, 0 failed**

| Test | Result |
|---|---|
| 8×8 integer, C = A·I; 64×64×64 Q15 bit-exact vs ARM; bad size refused via interrupt | PASS |
| 64×64×64: 32.98 µs in the PE array, 35.92 µs from START to the event seen by software: **driver + interrupt overhead 2.94 µs** | PASS |
| 8 jobs: 239.6 µs/job one after the other, 213.8 µs/job with ARM work overlapped (1.12×), identical results | PASS |
| Interrupt counts match the work (done 20, load A / load B / unload 18 each) | PASS |

### v2.4 and v2.5 on the board (v2.5 bitstream, -O2)

All tests pass and every result is bit-exact against the ARM. Matrix results are
the same as v2: sharing PE row 0 with the vector lanes costs nothing.

| Program | Result | Key numbers |
|---|---|---|
| `sw/test_8x8.c` | 4/4 PASS | 35 cycles |
| `sw/main.c` | PASS | 64³: 59.53 µs total, 4,123 cycles compute (34.98 µs), ARM 2,040 µs (34.3×); ping/pong 11.75 µs/job |
| `sw/test_prog.c` | 20/20 PASS | 64³ program 4,134 vs register 4,123 cycles; 8 × 16³ program 8.81 µs vs register 28.91 µs; C2 = A·(A·B) with `MOV` 4.15 µs vs 15.50 µs through DDR; 7 `MOV`s of 16 rows 170 cycles |
| `sw/test_vec.c` (new) | 8/8 PASS | see the table below |
| `sw/lms/lms_test.c` | bit-exact | v2 flow 51.64 µs/block |
| `sw/lms/lms_prog.c` | bit-exact (100 blocks) | v2.4 program flow **39.87 µs/block** vs v2 flow 58.44 µs (1.47×), 3 DMAs and 4 interrupts per block instead of 9 and 12 |

**Vector instructions on PE row 0 (`sw/test_vec.c`)**

| Size | PE-side cycles | Program run | With DMA in and out | ARM |
|---|---|---|---|---|
| 512 values (64 rows) | 83–85 (0.66 µs) | 2.8–3.3 µs | 17–19 µs | 14–26 µs |
| 4096 values (512 rows) | 531–533 (4.25 µs) | 6.3–6.5 µs | 75–79 µs | 113–202 µs |

One row of 8 values per clock, as in simulation. Vector instructions pay off
when the data is already on chip (for example after an `MMUL`); when every
vector goes to DDR and back, the DMA dominates.

**Where one LMS block spends its time (program flow, 8 taps, 64 samples)**

| Step | Time |
|---|---|
| Build Xaug on the ARM (8 shifted copies of x, d, zero rows) | 12.39 µs |
| DMA Xaug → Matrix A (2 KB) | 9.33 µs |
| Program run (hardware 3.70 µs = 462 cycles, rest start + interrupt) | 5.81 µs |
| DMA r → DDR (monitoring only) | 6.28 µs |
| Error power on the ARM (monitoring only) | 2.92 µs |
| DMA w → DDR (checking only) | 3.11 µs |
| **Total** | **39.84 µs** (ARM alone 10.2 µs) |

The PE array is busy for less than 10% of the block. The next gains come from
building Xaug in hardware (send only the new samples), monitoring every N blocks
instead of every block, and running many blocks from one START (`LOOP`/`WAIT`,
added in v2.7 as `lms_prog.c` flow c, to be measured).

The first `lms_prog` run showed 282 µs/block because the timed loop printed to
the UART (115200 baud); the printing now happens after the timer.

### v2.7 and v2.8 on the board (v2.8 bitstream, -O2)

All 7 programs pass, every result bit-exact against the ARM. Matrix and vector
speeds are the same as v2.5 (one extra clock per instruction from the loop
logic).

| Program | Result | Key numbers |
|---|---|---|
| `sw/test_8x8.c` | 4/4 PASS | 35 cycles |
| `sw/main.c` | PASS | 64³: 59.40 µs total, 4,123 cycles compute; ARM 2,064 µs (34.8×); ping/pong 11.77 µs/job |
| `sw/test_prog.c` | **31/31 PASS** | v2.2-v2.4 tests as before; v2.7: `LOOP`, nested loops, 8-chunk stream with `WAIT`/`PP`/`SIGNAL` (39.2 µs, one RUN), `WAIT` on ARM events, 5 loop/wait exceptions, `VADD` stream; v2.8: 16 `VSHIFT`s k = 0..15 (323 cycles), 64-row `VSHIFT` (81 cycles) |
| `sw/test_vec.c` | 8/8 PASS | 512 values 85 cycles, 4096 values 533 cycles |
| `sw/lms/lms_test.c` | bit-exact | v2 flow 51.52 µs/block |
| `sw/lms/lms_prog.c` | all four flows bit-exact vs ARM and Python | see below |

**Block-LMS per block (P = 8 taps, 64 samples, 100 blocks)**

| Flow | Time per block | vs ARM only | DMA per block | Interrupts per block | Who builds Xaug |
|---|---|---|---|---|---|
| ARM only | 10.59 µs | 1.00× | – | – | – |
| (a) v2: ARM starts every step | 59.33 µs | 0.18× | 9 | 12 | ARM |
| (b) v2.4: one program per block (`MOV`) | 40.36 µs | 0.26× | 3 | 4 | ARM |
| (c) v2.7: all blocks from one RUN (`LOOP`/`WAIT`/`SIGNAL`/`PP`) | 23.27 µs | 0.45× | 1 (2 KB) | 2.1 | ARM |
| **(d) v2.8: (c) + Xaug built on chip (`VSHIFT`)** | **5.59 µs** | **1.90×** | **1 (272 B)** | 2.1 | **PL** |

From (b) to (d) the ARM stops building the 2 KB data matrix and only copies
136 new samples; the DMA moves 7.5× less data, and both overlap with the
hardware (ping/pong). The PL now runs 689 cycles per block (5.5 µs), so the
**hardware is the limit again**, not the ARM or the DMA.

### Adaptive beamforming on the board (v2.8 bitstream, -O2, `sw/bf/bf_prog.c`)

No hardware change. 150 blocks per case; every case passes all four checks
(ARM vs Python, (a) 150/150 blocks vs ARM, (b) stream vs ARM, final weights vs
Python, all bit-exact). Logs and figures: [`sw/bf/results/`](sw/bf/results/).

| Case | Beams | LC | ARM only | (a) program per block | (b) stream, one RUN | Stream vs ARM | PL cycles | SINR out |
|---|---|---|---|---|---|---|---|---|
| 1 user + jammer | 1 | 32 | 19.89 µs | 25.27 µs | 6.89 µs | 2.9× | 850 | 29.0 dB |
| 4 users + jammer | 4 | 8 | 22.42 µs | 17.52 µs | 4.57 µs | 4.9× | 562 | 28.2–28.5 dB |
| 4 users + jammer | 4 | 16 | 37.75 µs | 19.87 µs | 5.34 µs | 7.1× | 658 | 28.5–28.6 dB |
| 4 users + jammer | 4 | 24 | 59.04 µs | 22.65 µs | 6.12 µs | 9.6× | 754 | 28.5–28.7 dB |
| 4 users + jammer (default) | 4 | 32 | 72.24 µs | 25.46 µs | 6.89 µs | 10.5× | 850 | 28.4–28.7 dB |
| **8 users** | **8** | 32 | 140.78 µs | 25.54 µs | **6.89 µs** | **20.4×** | 850 | **28.3–28.8 dB** |
| 8 users + jammer (9 sources > 7 nulls) | 8 | 32 | 140.81 µs | 25.56 µs | 6.89 µs | 20.4× | 850 | 1.4–24.4 dB |

The PL time is the same for 1, 4 or 8 beams (850 cycles at LC = 32), while the
ARM's time grows with the number of beams: with all 8 PE columns used, the
accelerator is **20.4× faster than the ARM**. The PL needs 12 more cycles per
snapshot (562 to 850 cycles for LC = 8 to 32), and the stream adds only about
0.09 µs per block, so the ARM and the DMA are hidden. The low SINR in the last row
comes from the scene (8 antennas cannot null 8 sources), not the hardware: the
board is bit-exact with the model there too.

## Implementation (Vivado 2020.1, xc7z010clg400-1)

| | v1 | **v2** | **v2.2** (+ program mode) | **v2.5** (+ `MOV`, vector lanes) | **v2.8** (+ loops, `VSHIFT`) |
|---|---|---|---|---|---|
| Clock | 100 MHz | **125 MHz** | **125 MHz** | **125 MHz** | **125 MHz** |
| Worst setup slack (WNS) | +0.192 ns | **+0.371 ns** | **+0.358 ns** | +0.185 ns (worst path inside AXI DMA) | +0.133 ns (worst path inside AXI DMA) |
| Worst hold slack (WHS) | +0.017 ns | +0.010 ns | +0.017 ns | +0.011 ns | +0.019 ns |
| Slice LUTs | 11,240 (64%) | **10,442 (59%)** | 10,887 (62%) | 13,003 (74%) | 13,611 (77%) |
| LUT as memory | 2,377 | **1,174** | 1,261 (incl. 64-word instruction memory) | – | – |
| Registers | 11,558 (33%) | 17,677 (50%) | 17,867 (51%) | 20,421 (58%) | 20,789 (59%) |
| BRAM tiles | 17 | 19.5 | 19.5 | 19.5 | 19.5 |
| DSP48 | 64 (80%) | 64 (80%) | 64 (80%) | **64 (80%)**, no extra DSPs | **64 (80%)** |

v2 runs 25% faster and still uses fewer LUTs: removing the per-PE LUTRAM and the
Cannon shift logic saves more than the second DMA, transpose and shadow
registers cost (those are mostly flip-flops). Program mode (v2.2) adds only
about 450 LUTs and 190 registers and keeps the 125 MHz clock. v2.8 (loops,
events and `VSHIFT`) adds about 600 LUTs over v2.5. The first v2.8 build
missed timing by 0.56 ns: the ping/pong flip (loop stack -> operand slot ->
`MOV` range check -> next state, 10 logic levels) was in one clock. The flip
is now decided while the instruction is fetched (the loop state cannot change
between fetch and decode), which removes it from that path at no extra cycle.

## Future plan

The goal is the SIMD Block-LMS co-processor from the original architecture: the
ARM loads a program once, the accelerator runs whole LMS blocks by itself, and
the DMA streams new samples in the background. Each step is checked in
simulation and on the board before the next one starts.

| Step | What | Status | Expected effect |
|---|---|---|---|
| v2 | Outer product, 2 DMAs, shadow registers, 125 MHz | ✅ done, tested on the board | 64³ in 59.4 µs, 34× faster than the ARM |
| v2.1 | Interrupt-driven driver (`simd_drv.c`, `test_irq.c`) | ✅ done, tested on the board | 2.94 µs driver + interrupt overhead per multiply; ARM free while the hardware runs |
| v2.2 | Program mode: instruction memory, decoder, exceptions; `CFG`, `MMUL`, `END` | ✅ done, tested on the board | 11 cycles overhead per `MMUL`; 8 small multiplies 3.3× faster than register mode |
| 1 (v2.4) | **`MOV`**: copy rows between Matrix A, B and C on chip (any direction), plus `PROG_ENTRY` for several resident programs | ✅ done, tested on the board | LMS 39.87 µs/block vs 58.44 µs (v2 flow) |
| 2 (v2.7) | **`LOOP`, `WAIT`, `SIGNAL`** + BRAM ping/pong (`PP` flag on `MMUL`, `MOV`, vector ops and `VSHIFT`; DMA-load events) | ✅ done, tested on the board (v2.8 bitstream) | LMS 23.27 µs/block, all blocks from one RUN |
| v2.8 | **`VSHIFT`**: shifted copies built on chip (data matrix of FIR / LMS from the raw samples) | ✅ done, tested on the board | **LMS 5.59 µs/block, 1.9× faster than the ARM**; 272 B DMA per block instead of 2 KB |
| 3 (v2.5) | **`SETS`, `VADD`, `VSUB`, `VMUL`, `VAXPY`** on PE row 0 used as 8 vector lanes (no extra DSPs) | ✅ done, tested on the board (8/8) | 1 row of 8 values per clock; LMS in its natural form (y = Xᵀw, e = d − y, w = w + μXe) is next |
| 4 | **`MTRANS`**, flag **ACC** (accumulate into C); LMS in natural form with the vector lanes (fewer cycles per block now that the PL is the limit) | next | general matrix/vector programs, K split over several `MMUL`s |
| 5a | **Adaptive beamforming** (`sw/bf`): complex Block-LMS, 8 antennas, up to 8 beams in the 8 PE columns, one RUN for all blocks; no new hardware | ✅ done, tested on the board (7 cases, bit-exact); RTL test 20 passes | **8 beams 20.4× faster than the ARM** (6.89 vs 140.8 µs per block), 4 beams 10.5×; nulls of 51–68 dB, SINR −11 → +28.5 dB |
| 5 | RF demo and report | final | LMS and beamforming on MATLAB/Python RF samples (`gen_lms_data.py`, `gen_bf_data.py --from-file`), measured speed-up vs ARM |

Not planned: a larger PE array (the xc7z010 has 80 DSPs, the 8×8 array uses 64)
or 4 HP ports (loading is already hidden by ping/pong; compute dominates).

## Problems already solved (from v1)
- **Board model:** the lab boards are the original Zybo (JTAG cable "Digilent Zybo",
  serial 210279…). With the Zybo Z7-10 preset the DDR returns corrupted bits and
  programs crash before `main()`. The scripts use the original Zybo by default.
- **JP5 on SD:** the board then boots its own SD card during tests. Set JP5 to JTAG.
- **Spaces in the path:** Vivado passes board-file paths to its sub-runs unquoted.
  Use a path without spaces.
