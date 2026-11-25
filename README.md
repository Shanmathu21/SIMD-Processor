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

> **Status (branch `v2.5-pe-row`):** **v2.5** (vector instructions on PE row 0, no extra DSPs) on top of **v2.4** (`MOV`, `PROG_ENTRY`), **v2.2** (program mode), **v2.1** (interrupt driver) and **v2** pass all simulation testbenches, meet timing at 125 MHz and pass every board test (see Board results). That hardware is in [`hw/mm_system_v25.xsa`](hw/mm_system_v25.xsa); the v2.2 hardware stays in [`hw/mm_system.xsa`](hw/mm_system.xsa).
> **v2.7** (`LOOP`, `WAIT`, `SIGNAL`, ping/pong `PP` flag, DMA-load events) is now added on top of v2.5: written, **not yet simulated, built or tested on the board**, so the XSA above is still v2.5. Check it with `scripts/run_all_tests.tcl` (`tb_mm_prog_system` tests 13–18), then `sw/test_prog.c` (TEST 11–16), `sw/test_vec.c` and `sw/lms/lms_prog.c` (flow c).
>
> **Note:** this branch started from `dev` at 8d15d8b (v2.4) to try the PE-row-0 vector lanes; v2.7 was then brought over from `dev` (419b009). `dev` also has a different v2.5 (a separate 8-DSP vector unit), which is not in this branch.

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
| `lms/lms_prog.c` | Block-LMS three ways, all bit-exact with the ARM and Python: (a) v2 flow, (b) **v2.4** one program per block (`MOV` keeps r, g, w in the PL), (c) **v2.7** all blocks from ONE `RUN`, Xaug streamed into the free BRAM half; time per block compared |

Use one `.c` file with a `main()` per Vitis application. Build with **-O2** for
fair ARM timings (the Debug default -O0 makes the ARM about 7× slower).

## Program mode (v2.2, v2.4, v2.5, v2.7)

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
| 9, 11, 15 | `VPERM MTRANS` | planned | illegal-instruction fault for now |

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
| `tb_mm_axil_regs`: load registers, HWCFG, program-mode registers, refused sizes (v2.4 adds PROG_ENTRY, v2.7 adds EVENT, SIG_FLAGS, SIG_COUNT, PROG_STATUS bits 7:4; HWCFG 0x007D0207) | 63 (v2.2) | PASS up to v2.5; v2.7 checks not yet run |
| `tb_mm_accel_system`: 8³ to 64³, non-square, TA, pong half, saturation, **ping/pong overlap** | 9,199 | PASS |
| `tb_mm_prog_system`: programs, 3 MMULs / one IRQ, all exceptions, ABORT, register mode after programs (v2.2); `MOV` chain, six directions, 512-row `MOV`, `MOV` exceptions, PROG_ENTRY (v2.4); `VADD`/`VSUB`/`VMUL`/`VAXPY` bit-exact, shared-port and in-place, 7 vector exceptions, `MMUL` → vector → `MMUL` in one program (v2.5, tests 11–12); loops, nested loops, 4-chunk ping/pong stream with `WAIT` on DMA events, `WAIT` on ARM events, loop / timeout / abort-in-`WAIT` exceptions, `VADD` with `PP` in a stream (v2.7, tests 13–18) | 12,276 (up to v2.5) | PASS up to v2.5; v2.7 tests not yet run |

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

## Implementation (Vivado 2020.1, xc7z010clg400-1)

| | v1 | **v2** | **v2.2** (+ program mode) | **v2.5** (+ `MOV`, vector lanes) |
|---|---|---|---|---|
| Clock | 100 MHz | **125 MHz** | **125 MHz** | **125 MHz** |
| Worst setup slack (WNS) | +0.192 ns | **+0.371 ns** | **+0.358 ns** | +0.185 ns (worst path inside AXI DMA) |
| Worst hold slack (WHS) | +0.017 ns | +0.010 ns | +0.017 ns | +0.011 ns |
| Slice LUTs | 11,240 (64%) | **10,442 (59%)** | 10,887 (62%) | 13,003 (74%) |
| LUT as memory | 2,377 | **1,174** | 1,261 (incl. 64-word instruction memory) | – |
| Registers | 11,558 (33%) | 17,677 (50%) | 17,867 (51%) | 20,421 (58%) |
| BRAM tiles | 17 | 19.5 | 19.5 | 19.5 |
| DSP48 | 64 (80%) | 64 (80%) | 64 (80%) | **64 (80%)**, no extra DSPs |

v2 runs 25% faster and still uses fewer LUTs: removing the per-PE LUTRAM and the
Cannon shift logic saves more than the second DMA, transpose and shadow
registers cost (those are mostly flip-flops). Program mode (v2.2) adds only
about 450 LUTs and 190 registers and keeps the 125 MHz clock.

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
| 2 (v2.7) | **`LOOP`, `WAIT`, `SIGNAL`** + BRAM ping/pong (`PP` flag on `MMUL`, `MOV` and vector ops; DMA-load events) | written on top of v2.5, simulation and board test next | N LMS blocks from one START while the DMA loads the next samples into the other half |
| 3 (v2.5) | **`SETS`, `VADD`, `VSUB`, `VMUL`, `VAXPY`** on PE row 0 used as 8 vector lanes (no extra DSPs) | ✅ done, tested on the board (8/8) | 1 row of 8 values per clock; LMS in its natural form (y = Xᵀw, e = d − y, w = w + μXe) is next |
| 4 | **`MTRANS`**, **`VPERM`**, flag **ACC** (accumulate into C) | later | general matrix/vector programs, K split over several `MMUL`s |
| 5 | RF demo and report | final | LMS on MATLAB/Python RF samples (`sw/lms/gen_lms_data.py`), measured speed-up vs ARM |

Not planned: a larger PE array (the xc7z010 has 80 DSPs, the 8×8 array uses 64)
or 4 HP ports (loading is already hidden by ping/pong; compute dominates).

## Problems already solved (from v1)
- **Board model:** the lab boards are the original Zybo (JTAG cable "Digilent Zybo",
  serial 210279…). With the Zybo Z7-10 preset the DDR returns corrupted bits and
  programs crash before `main()`. The scripts use the original Zybo by default.
- **JP5 on SD:** the board then boots its own SD card during tests. Set JP5 to JTAG.
- **Spaces in the path:** Vivado passes board-file paths to its sub-runs unquoted.
  Use a path without spaces.
