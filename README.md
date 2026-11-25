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

> **Status:** v2 works on the board (original Zybo). On branch `dev`: **v2.1** (interrupt-driven driver, software only) and **v2.2** (program mode: instruction memory, decoder, exceptions) are written but **not yet simulated or built**. Run `scripts/run_all_tests.tcl` and the board tests `sw/test_irq.c` / `sw/test_prog.c` before relying on them.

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
| `prog_ctrl` (v2.2) | `rtl/mm_prog_ctrl.v` | PC, 64-word instruction memory, decoder, exceptions; drives the sequencer when a program runs |
| `ctrl_regs` | `rtl/mm_axil_regs.v` | registers, size checks, cycle counter, IRQ; reports clock and version (`HWCFG`) |
| `stream_loader_a`, `stream_loader_b` | `rtl/mm_axis_loader.v` | one DMA stream into one BRAM each |
| `sequencer` | `rtl/mm_tile_ctrl.v` | tiling, one A + one B BRAM read per clock, shadow read-out |
| `transpose_feed` | `rtl/mm_transpose_feed.v` | A rows → A columns (double buffer), B and control aligned |
| `pe_array_8x8` | `rtl/mm_pe_array.v`, `rtl/mm_pe.v` | 64 multiply-accumulate PEs (DSP48) + shadow registers |
| `write_back` | `rtl/mm_writeback.v` | 3-stage: register, round + shift 15, saturate → BRAM C |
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
| **0x4C** | **HWCFG** | R | {clock MHz, version 2, 0} = 0x007D0200 |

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
| `simd_isa.h` | **v2.2** instruction encoding: opcodes, flags, `I_CFG`, `I_MMUL`, `I_END`, exception causes |
| `test_prog.c` | **v2.2** board test: programs, 3 MMULs with one interrupt, every exception incl. ABORT, program vs register mode (needs the v2.2 bitstream) |

Use one `.c` file with a `main()` per Vitis application. Build with **-O2** for
fair ARM timings (the Debug default -O0 makes the ARM about 7× slower).

## Program mode (v2.2, branch `dev`)

The ARM writes a program into the instruction memory and starts it once;
`prog_ctrl` fetches, decodes and runs it and raises **one** interrupt at
`END` (or on a fault). Register mode (v2) still works when no program runs.

```
 31    28 27    24 23      16 15       8 7        0
+--------+--------+----------+----------+----------+
|  OPC   | FLAGS  |    RD    |   RS1    |   RS2    |    memory operand = {MEM[1:0], SLOT[5:0]}
+--------+--------+----------+----------+----------+    MEM 0 A, 1 B, 2 C; SLOT = BRAM row / 8
```

| Opc | Instruction | v2.2 | Meaning |
|---|---|---|---|
| 0 | `TRAP` | ✅ | illegal instruction; empty memory is all zero, so it traps |
| 1 | `END` | ✅ | stop, PROG_STATUS.DONE, interrupt |
| 2 | `CFG m, n, k` | ✅ | sizes for the next multiplies |
| 10 | `MMUL c, a, b` | ✅ | C = A · B; FLAGS bit0 Q15, bit1 TA (bit2 ACC, bit3 PP reserved) |
| 3–9, 11–14 | `SETS MOV VADD VSUB VMUL VAXPY VPERM MTRANS LOOP WAIT SIGNAL` | planned | illegal-instruction fault for now |

| Register | Offset | Meaning |
|---|---|---|
| PROG_CTRL | 0x50 | W: bit0 RUN (from address 0), bit1 ABORT |
| PROG_STATUS | 0x54 | bit0 RUNNING, bit1 DONE, bit2 FAULT, bit3 SAT |
| PROG_PC / EXC_CAUSE / EXC_PC | 0x58 / 0x5C / 0x60 | program counter, exception cause, faulting address |
| IMEM_DEPTH | 0x64 | 64 (reads 0 on v2) |
| IMEM[i] | 0x400 + 4·i | instruction words (writes ignored while running) |

| EXC_CAUSE | Name | When |
|---|---|---|
| 1 | ILLEGAL | `TRAP` or an opcode not implemented yet |
| 2 | OPERAND | operand in the wrong memory, reserved flag set, `CFG` with flags |
| 3 | SIZE | M/N/K zero or not a multiple of 8, or a matrix does not fit from its slot |
| 4 | PC | ran past the last word without `END` |
| 5 | ABORT | PROG_CTRL.ABORT; taken after the current instruction, EXC_PC = next one |

Each instruction runs through FETCH → DECODE → (size check, 2 clocks) →
ISSUE → WAIT, about 6 clocks of overhead per `MMUL`.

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
The last one writes `vivado/mm_system.xsa` (bitstream included). In Vitis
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
| `tb_mm_axil_regs`: new load registers, HWCFG, refused sizes | 43 | PASS |
| `tb_mm_accel_system`: 8³ to 64³, non-square, TA, pong half, saturation, **ping/pong overlap** | 9,199 | PASS |
| `tb_mm_prog_system` (v2.2): programs, 3 MMULs / one IRQ, all exceptions, ABORT, register mode after programs | — | not yet run |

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

## Synthesis (before implementation)
Sum of the separately synthesized blocks: about **11.9k LUTs (68%)**, **19.1k
flip-flops (54%)**, **64 DSP48 (80%)** of the xc7z010. The HP0 SmartConnect alone
is about 3.5k LUTs; it can be swapped for an AXI Interconnect if space or timing
gets tight.

## Board results
Not measured yet (implementation and bitstream still to run). The v1 baseline on
the board, for comparison:

| v1 on the board | Time |
|---|---|
| 64×64×64, compute | 48.1 µs |
| 64×64×64, total with DMA in/out | 94.1 µs |
| 64×64×64, ARM only (-O2) | 1,834.6 µs (accelerator 19.5× faster) |
| Block LMS P=8, L=64, per block | 66.0 µs (ARM alone 9.7 µs) |

## Problems already solved (from v1)
- **Board model:** the lab boards are the original Zybo (JTAG cable "Digilent Zybo",
  serial 210279…). With the Zybo Z7-10 preset the DDR returns corrupted bits and
  programs crash before `main()`. The scripts use the original Zybo by default.
- **JP5 on SD:** the board then boots its own SD card during tests. Set JP5 to JTAG.
- **Spaces in the path:** Vivado passes board-file paths to its sub-runs unquoted.
  Use a path without spaces.
