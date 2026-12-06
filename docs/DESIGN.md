# Design reference

Technical reference of the final design: data path, blocks, register map, instruction set,
timing and driver API. For an overview see the [README](../README.md); for the approach and
all measured results see [FINAL.md](../FINAL.md).

## 1. Data path

```
 DDR --HP0--> AXI DMA 0 --MM2S--> stream_loader_a --> Matrix A BRAM --+
 DDR --HP2--> AXI DMA 1 --MM2S--> stream_loader_b --> Matrix B BRAM --+
                                                                     | port B: 1 row of A + 1 row of B per clock
 ctrl_regs (AXI-Lite) --> prog_ctrl --> sequencer -------------------+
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

Each BRAM is 512 × 128 bit, true dual port: one row holds 8 signed 16-bit values, a whole
BRAM holds 4,096 values (one 64×64 matrix). One port of each BRAM faces the DMA and the
other the compute side, so loading and computing never compete for a port. Rows 0–255 and
256–511 are the ping and pong halves used by streaming programs.

**Why the outer product needs no per-PE buffers.** A systolic (Cannon) array must give all
64 PEs 64 different A values and 64 different B values at the start of a tile, but a BRAM
delivers only 8 values per clock. The outer product broadcasts instead: each A value goes
to the 8 PEs of one row, each B value to the 8 PEs of one column, so 8 + 8 values per
clock, exactly one 128-bit row from each BRAM, keep all 64 PEs busy.

**The transpose costs no throughput.** The outer product needs a column of A, but the BRAM
stores rows. `transpose_feed` writes the 8 rows of an 8×8 block into one register bank while
it reads columns from the other bank; in steady state it delivers one column per clock, and
the only cost is about 8 clocks of latency at the start of a multiply. With the `TA` flag
(A stored transposed) the rows go straight through.

**Shadow registers.** When a tile is finished, the 64 accumulators are copied into shadow
registers in one clock. `write_back` reads them out one row per clock while the
accumulators already work on the next tile.

**Arithmetic.** 16×16-bit signed products, 48-bit accumulation in the DSP48. In Q15 mode
the result is rounded and shifted, `(acc + 2^14) >> 15`; every result is saturated to
16 bits and the saturation is reported in `STATUS.SAT`.

## 2. Blocks in the block design

| Block | Source | Function |
|---|---|---|
| `processing_system7_0` | Xilinx IP | ARM, DDR, FCLK0 = 125 MHz, GP0 + HP0 + HP2 |
| `axi_dma_0` | Xilinx IP | A into the PL (MM2S) and C back to DDR (S2MM), on HP0 |
| `axi_dma_1` | Xilinx IP | B into the PL (MM2S only), on HP2 |
| `ps7_0_axi_periph`, `axi_smc`, `axi_smc_1` | Xilinx IP | control interconnect (GP0); one SmartConnect per HP port |
| `bram_matrix_a/b/c` | Xilinx IP | 512 × 128-bit true dual-port BRAM each |
| `rst_ps7_0_125M`, `irq_concat` | Xilinx IP | reset, 4 interrupts |
| `ctrl_regs` | `rtl/mm_axil_regs.v` | registers, size checks, cycle counter, interrupt; reports clock and version (`HWCFG`) |
| `prog_ctrl` | `rtl/mm_prog_ctrl.v` | PC, 64-word instruction memory, decoder, exceptions, 4-level loop stack, 8 event counters; drives the sequencer and the vector unit |
| `vector_unit` | `rtl/mm_vector_unit.v` | `MOV` and `VSHIFT` (one 128-bit row per clock); reads one x and one y row per clock, drives PE row 0 as 8 lanes, rounds / saturates and writes the result row |
| `stream_loader_a`, `stream_loader_b` | `rtl/mm_axis_loader.v` | one DMA stream into one BRAM each; signals the end of each transfer (`WAIT` events 6 / 7) |
| `sequencer` | `rtl/mm_tile_ctrl.v` | tiling, one A + one B BRAM read per clock, shadow read-out; lends port B of A / B to the vector unit |
| `transpose_feed` | `rtl/mm_transpose_feed.v` | A rows → A columns (double buffer), B and control aligned |
| `pe_array_8x8` | `rtl/mm_pe_array.v`, `rtl/mm_pe.v` | 64 multiply-accumulate PEs (DSP48) + shadow registers; row 0 doubles as 8 vector lanes (A·B + C) |
| `write_back` | `rtl/mm_writeback.v` | register, round + shift, saturate → BRAM C; lends port A of C to the vector unit |
| `stream_unloader` | `rtl/mm_axis_unloader.v` | Matrix C BRAM → DMA 0 stream |

Fixed addresses: `ctrl_regs` **0x43C0_0000**, AXI DMA 0 **0x4040_0000**, AXI DMA 1 **0x4041_0000**.

## 3. Register map (`ctrl_regs`)

| Offset | Name | Access | Meaning |
|---|---|---|---|
| 0x00 | CTRL | W | bit0 START a register-mode multiply |
| 0x04 | STATUS | R | bit0 BUSY, 1 DONE, 2 SAT, 3 ERR, 4 UNLOAD_BUSY |
| 0x08 / 0x0C | IRQ_EN / IRQ_STAT | RW / W1C | interrupt enable / pending |
| 0x10–0x18 | DIM_M, DIM_N, DIM_K | RW | matrix sizes, multiples of 8, at most 248 |
| 0x1C–0x24 | A_BASE, B_BASE, C_BASE | RW | first BRAM row of each matrix |
| 0x28 | OPTIONS | RW | bit0 Q15, bit1 TA (A stored as Aᵀ) |
| 0x2C | LOAD_B_ADDR | RW | first Matrix B row for the next DMA 1 stream (re-arms the loader) |
| 0x30 | LOAD_A_ADDR | RW | first Matrix A row for the next DMA 0 stream (re-arms the loader) |
| 0x34 | LOAD_A_COUNT | R | rows received by the A loader |
| 0x38 / 0x3C | UNLOAD_ADDR / UNLOAD_ROWS | RW | Matrix C rows to send to DDR; writing ROWS starts the stream |
| 0x40 | CYCLES | R | clock cycles of the last multiply |
| 0x44 | INFO | R | 0x4D08_0200 = {0x4D, array size 8, BRAM depth 512} |
| 0x48 | LOAD_B_COUNT | R | rows received by the B loader |
| 0x4C | HWCFG | R | 0x007D_0208 = {clock 125 MHz, version 2, feature level 8} |
| 0x50 | PROG_CTRL | W | bit0 RUN (from PROG_ENTRY), bit1 ABORT |
| 0x54 | PROG_STATUS | R | bit0 RUNNING, 1 DONE, 2 FAULT, 3 SAT, 4 WAITING, bits 7:5 loop depth |
| 0x58 / 0x5C / 0x60 | PROG_PC / EXC_CAUSE / EXC_PC | R | program counter, exception cause, faulting address |
| 0x64 | IMEM_DEPTH | R | number of instruction words (64) |
| 0x68 | PROG_ENTRY | RW | first instruction executed by RUN, so several programs can stay resident |
| 0x6C | EVENT | RW | W: bits 7:0 add 1 to events 0–7, bits 15:8 clear them; R: 8 × 4-bit counters. Events 6 / 7 also count finished DMA loads into A / B |
| 0x70 / 0x74 | SIG_FLAGS / SIG_COUNT | W1C / R | bit n set by `SIGNAL n` / number of `SIGNAL`s since RUN |
| 0x400 + 4·i | IMEM[i] | RW | instruction words (writes are ignored while a program runs) |

START is refused (`STATUS.ERR`, interrupt) if a size is 0, not a multiple of 8, too large,
or a matrix does not fit in its BRAM. START and RUN are ignored while the accelerator is
busy. The interrupt is raised by a register-mode DONE / ERR and by a program END, fault
or `SIGNAL`; PROG_STATUS and SIG_FLAGS tell which.

## 4. Program mode

The ARM writes a program into the instruction memory and starts it once; `prog_ctrl`
fetches, decodes and runs it and raises one interrupt at `END` (or on a fault). Register
mode still works when no program runs.

```
 31    28 27    24 23      16 15       8 7        0
+--------+--------+----------+----------+----------+
|  OPC   | FLAGS  |    RD    |   RS1    |   RS2    |    memory operand = {MEM[1:0], SLOT[5:0]}
+--------+--------+----------+----------+----------+    MEM 0 A, 1 B, 2 C; SLOT = BRAM row / 8
```

| Opc | Instruction | Meaning |
|---|---|---|
| 0 | `TRAP` | illegal instruction; empty memory is all zero, so it traps |
| 1 | `END` | stop, PROG_STATUS.DONE, interrupt |
| 2 | `CFG m, n, k` | sizes for the following instructions |
| 3 | `SETS s` | scalar s = {RS1, RS2} (16 bit) for `VAXPY` |
| 4 | `MOV dst, src, slots` | copy `slots` × 8 rows from one memory to another (A, B, C; not the same one) inside the PL |
| 5 | `VADD d, x, y` | d = x + y, element-wise on the M × N block set by `CFG` (M·N/8 rows) |
| 6 | `VSUB d, x, y` | d = x − y |
| 7 | `VMUL d, x, y` | d = x · y; flag Q15 = round and shift by 15 |
| 8 | `VAXPY d, x, y` | d = s · x + y; flag Q15 |
| 9 | `VSHIFT d, s, k` | d = s shifted by k values (0–255): row i of d = values 8i+k … 8i+k+7 of s read as one long vector; s and d in different memories; 1 row per clock |
| 10 | `MMUL c, a, b` | C = A · B; flags Q15, TA |
| 11 | `MTRANS` | reserved (illegal-instruction fault) |
| 12 | `LOOP count, end` | repeat the following instructions up to address `end`, `count` times (1–255); 4 levels; FLAGS bits 2:0 = ping/pong memories (A, B, C) |
| 13 | `WAIT ev, timeout` | wait until event `ev` (0–7) has a count, then take one; timeout in units of 1,024 clocks, 0 = forever |
| 14 | `SIGNAL n` | set SIG_FLAGS bit n, count SIG_COUNT, interrupt the ARM, keep running |

Flags: bit0 **Q15** (round, shift by 15), bit1 **TA** (A stored transposed), bit2 ACC
(reserved, must be 0), bit3 **PP** (ping/pong, allowed on `MMUL`, `MOV`, `VSHIFT` and the
vector instructions).

| EXC_CAUSE | Name | When |
|---|---|---|
| 1 | ILLEGAL | `TRAP` or an opcode that is not implemented |
| 2 | OPERAND | operand in the wrong memory, reserved flag set, flags on `CFG` / `MOV` / `SETS`, `MOV` with source = destination, vector operation with x and y in the same memory, `VADD` / `VSUB` with the Q15 flag |
| 3 | SIZE | M / N / K zero or not a multiple of 8, a matrix or vector block does not fit from its slot, `MOV` of 0 slots or past the end of a memory |
| 4 | PC | ran past the last word without `END`, or PROG_ENTRY beyond the memory |
| 5 | ABORT | PROG_CTRL.ABORT; taken after the current instruction (at once inside a `WAIT`), EXC_PC = next instruction |
| 6 | LOOP | a fifth nested `LOOP`, or an inner loop that ends after its outer loop |
| 7 | TIMEOUT | `WAIT` timed out |

**Execution.** Each instruction runs through FETCH → DECODE → size check (2 clocks) →
ISSUE → WAIT → NEXT; NEXT jumps back to the loop start, leaves a finished loop or steps the
PC. This costs about 10 clocks per instruction: negligible for large multiplies (about
0.3 % of a 64×64×64 `MMUL`), but noticeable on small blocks.

### On-chip copies: `MOV`

`MOV` runs in `vector_unit` on the compute-side BRAM ports (port B of A and B, lent by the
sequencer; port A of C, lent by `write_back`). The matrix engine is idle while a `MOV` runs
and the DMA-side ports stay free, so streaming to and from DDR is not disturbed. One
128-bit row per clock: n rows take n + 4 clocks plus about 3 clocks of decode. A result in
C becomes the next operand without a round trip through DDR:

```
CFG  16, 16, 16
MMUL Q15  C[0]   = A[0] * B[0]       ; C1 = A * B
MOV  B[256] <- C[0], 4 slots         ; C1 -> Matrix B, inside the PL
MMUL Q15  C[64]  = A[0] * B[256]     ; C2 = A * C1
END                                  ; one interrupt
```

### Streaming: `LOOP`, `WAIT`, `SIGNAL`, `PP`

`LOOP`, `WAIT`, `SIGNAL` and the `PP` flag let one RUN process a whole stream while the DMA
fills the other half of a BRAM. On every second pass of a loop, an operand of an
instruction with `PP` moves to the other half (row + 256) if its memory is in the loop's
ping/pong mask. The loaders count every finished DMA transfer as event 6 (A) or 7 (B), so a
`WAIT` continues as soon as its data has arrived; events are counters, so two transfers that
finish before the `WAIT` are both counted.

Block-LMS as one program (flow c of [`sw/lms/lms_prog.c`](../sw/lms/lms_prog.c), 8 taps,
64 samples per block):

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

The ARM loads block 0, starts the program, loads block 1 into the other half and, after
each `SIGNAL`, loads the next block; it reads w once at the end. Flow d additionally builds
the data matrix on chip with `VSHIFT` (below), so the ARM sends only the new samples.

### Vector lanes on PE row 0

`VADD`, `VSUB`, `VMUL` and `VAXPY` run on the 8 PEs of row 0 of the existing array, used as
8 vector lanes, so they need no extra DSPs (64 of the 80 DSP48 are used). During a vector
instruction the sequencer is idle and rows 1–7 do nothing; in `MMUL` the array works
normally.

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
| `VAXPY` | x | s | y (× 2¹⁵ in Q15) | s · x + y |

- A select in front of the DSP input registers of row 0 (`vmode`) switches the row to lane
  mode; the C input and lane mode are tied off for rows 1–7, so synthesis removes that logic.
- `vector_unit` reads one row of x and one of y per clock (they must be in different
  memories), sends them to row 0, takes the 8 results (`lane_res`), rounds and saturates them
  and writes one row to the destination.
- 64 rows (512 values) take 83 cycles; when the destination shares a memory with x or y the
  port is shared and it takes 139.
- With `PP` the lanes follow the ping/pong halves like `MMUL` and `MOV`, e.g.
  `LOOP n (ping/pong A, C) { WAIT; VADD PP C[0] = A[0] + B[0]; SIGNAL }`.

### Shifted copies on chip: `VSHIFT`

FIR and LMS filters need the input x as P shifted copies, one per tap: the data matrix X
with X[k][j] = x(n0 − k + j). Building it on the ARM and sending it by DMA costs about
2 KB per block; `VSHIFT d, s, k` builds each copy in the PL from the raw samples:

```
 source rows   [x0 x1 x2 x3 x4 x5 x6 x7][x8 x9 ...]
 VSHIFT k = 3  [x3 x4 x5 x6 x7 x8 x9 x10][x11 ...]    row i = values 8i+3 .. 8i+10
```

- It is the `MOV` engine with a lane shift: it keeps the previous source row in a register
  and writes lanes k..7 of that row and lanes 0..k−1 of the next one, so it still writes one
  row per clock (n rows read n + 1 rows). Shifts of 8 or more add k/8 to the source row in
  `prog_ctrl`. No DSPs; the extra logic is an 8-to-1 lane multiplexer on 128 bits.
- Checks: source and destination in different memories, not the scalar memory, no flags
  except PP, and the block (plus one row) must fit.
- In Block-LMS (flow d) the ARM sends only `[d (64) | x(n0−8 … n0+63) (72)]` = 136 values
  (272 bytes instead of 2,048) per block; the program does `WAIT`, 9 `VSHIFT`s (d and the 8
  taps), `SIGNAL`, then the `MMUL` / `MOV` steps above.

## 5. Driver API (`sw/simd_drv.h`)

Every function returns `SIMD_OK` (0) or a negative `SIMD_E_*` code. The DMAs are driven
through their registers (helpers in `sw/mm_accel.h`), so no `XAxiDma` driver is needed.

| Function | Purpose |
|---|---|
| `simd_init()` | interrupt controller and the 4 PL interrupts (done, load A, load B, unload) |
| `simd_load(mat, buf, rows, bram_row)` | DMA rows into Matrix A or B (`SIMD_MAT_A` / `SIMD_MAT_B`) |
| `simd_unload(buf, rows, bram_row)` | DMA rows of Matrix C back to DDR |
| `simd_mmul(&op)` | one register-mode multiply (`simd_mmul_t`: sizes, base rows, Q15 / TA) |
| `*_start(...)` + `simd_wait(events, timeout_us)` | non-blocking versions of the above |
| `simd_prog_load(code, words)`, `simd_prog_run(timeout_us)` | load (and verify) a program, run it to `END` |
| `simd_prog_load_at`, `simd_prog_run_at`, `simd_prog_start_at` | several resident programs, each started at its own address |
| `simd_prog_abort()`, `simd_prog_result(&r)`, `simd_exc_name(cause)` | stop a program, read status, PC, exception and cycles |
| `simd_event_set/clear/counts`, `simd_sig_count/flags`, `simd_wait_signal(n, timeout_us)` | events and `SIGNAL`s for streaming |
| `simd_get_stats`, `simd_strerror` | interrupt counts, cycle totals, error texts |

## 6. Cycle counts and timing

Register-mode multiplies in the system testbench:

| M × N × K | Cycles | PE utilisation |
|---|---:|---:|
| 8 × 8 × 8 | 35 | 23 % |
| 16 × 16 × 16 | 91 | 70 % |
| 24 × 16 × 32 | 219 | 88 % |
| 64 × 64 × 64 | 4,123 | 99.3 % |

Small sizes pay for the transpose start-up and the pipeline depth, which larger sizes hide.
At 125 MHz, 64×64×64 takes 33.0 µs of compute.

**Timing closure.** The ping/pong operand flip (loop stack → operand slot → `MOV` range
check → next state, 10 logic levels) first sat in one clock and missed timing by 0.56 ns.
The flip is now decided while the instruction is fetched (the loop state cannot change
between fetch and decode), which removes it from the critical path at no extra cycle. The
worst remaining setup path (+0.133 ns) is inside the AXI DMA IP.
