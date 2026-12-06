# SIMD Processor on Zynq-7010

**A programmable SIMD co-processor for adaptive signal processing on the Digilent Zybo:
an 8×8 DSP48 matrix engine with its own instruction set, vector lanes and DMA streaming.**

![Vivado / Vitis 2020.1](https://img.shields.io/badge/Vivado%20%2F%20Vitis-2020.1-0b5394)
![Board: Zybo Zynq-7010](https://img.shields.io/badge/board-Zybo%20Zynq--7010-e06c00)
![PL clock 125 MHz](https://img.shields.io/badge/PL%20clock-125%20MHz-2e7d32)
![RTL checks: 25,037 passed](https://img.shields.io/badge/RTL%20checks-25%2C037%20passed-brightgreen)
![Board tests: bit-exact](https://img.shields.io/badge/board%20tests-bit--exact-brightgreen)

The ARM Cortex-A9 loads a short program into the accelerator once. The programmable
logic then runs whole blocks of work by itself (matrix products, element-wise vector
maths, adaptive-filter updates) while two AXI DMAs stream new samples into the free
half of its on-chip memories. Two applications run on top of it, a **Block-LMS
adaptive filter** and **adaptive beamforming** for an 8-antenna array, and every
result is **bit-exact** against an ARM reference and a Python model.

<p align="center">
  <img src="docs/system_architecture.png" alt="Final system architecture" width="100%">
</p>

## Highlights

| Workload (measured on the board, all bit-exact) | Accelerator | ARM Cortex-A9 alone (-O2) | Speed-up |
|---|---:|---:|---:|
| Matrix multiply 64×64×64 (load + compute + unload) | 59.40 µs | 2,064 µs | **34.8×** |
| Block-LMS, 8 taps, 64 samples per block | 5.59 µs/block | 10.59 µs/block | **1.9×** |
| Adaptive beamforming, 8 antennas, 4 beams | 6.89 µs/block | 72.24 µs/block | **10.5×** |
| Adaptive beamforming, 8 antennas, 8 beams | 6.89 µs/block | 140.78 µs/block | **20.4×** |

- **64 multiply-accumulate PEs** (one DSP48 each) in an outer-product array: 4,123 cycles
  for 64×64×64, **99.3 % PE utilisation**.
- **Own instruction set** of 14 instructions: matrix multiply, on-chip copies, vector
  operations, shifted copies, hardware loops and DMA synchronisation.
- **Vector lanes without extra DSPs:** PE row 0 doubles as 8 SIMD lanes (A·B + C per lane).
- **Streaming:** `LOOP`, `WAIT`, `SIGNAL` and ping/pong BRAM halves let one start process
  a whole stream while the DMA refills the other half.
- **125 MHz, timing met** (WNS +0.133 ns): 13,611 LUTs (77 %), 64 DSP48 (80 %), 19.5 BRAM tiles.
- **Verified at three levels:** 8 self-checking RTL testbenches (25,037 checks), a C model
  of the accelerator, and tests on the board.

## Contents

- [Architecture](#architecture)
- [Instruction set](#instruction-set)
- [Applications](#applications)
- [Getting started](#getting-started)
- [Verification](#verification)
- [Implementation](#implementation)
- [Repository layout](#repository-layout)
- [Development steps](#development-steps)
- [Documentation](#documentation)

## Architecture

| Block | Source | Function |
|---|---|---|
| `ctrl_regs` | [`rtl/mm_axil_regs.v`](rtl/mm_axil_regs.v) | AXI-Lite registers, size checks, cycle counter, interrupt |
| `prog_ctrl` | [`rtl/mm_prog_ctrl.v`](rtl/mm_prog_ctrl.v) | program controller: 64-word instruction memory, decoder, exceptions, 4-level loop stack, 8 event counters |
| `sequencer` | [`rtl/mm_tile_ctrl.v`](rtl/mm_tile_ctrl.v) | 8×8 tiling; reads one A row and one B row per clock |
| `transpose_feed` | [`rtl/mm_transpose_feed.v`](rtl/mm_transpose_feed.v) | double-buffered 8×8 transpose: A rows in, A columns out, one per clock |
| `pe_array_8x8` | [`rtl/mm_pe_array.v`](rtl/mm_pe_array.v), [`rtl/mm_pe.v`](rtl/mm_pe.v) | 64 DSP48 multiply-accumulate PEs with shadow registers; row 0 doubles as 8 vector lanes |
| `write_back` | [`rtl/mm_writeback.v`](rtl/mm_writeback.v) | 3-stage pipeline: register, Q15 rounding and shift, saturation → Matrix C |
| `vector_unit` | [`rtl/mm_vector_unit.v`](rtl/mm_vector_unit.v) | `MOV`, `VSHIFT` and the vector instructions on PE row 0 |
| `stream_loader_a/b` | [`rtl/mm_axis_loader.v`](rtl/mm_axis_loader.v) | DMA stream → Matrix A / B BRAM; reports each finished load as an event |
| `stream_unloader` | [`rtl/mm_axis_unloader.v`](rtl/mm_axis_unloader.v) | Matrix C BRAM → DMA stream |
| Xilinx IP | [`scripts/create_mm_bd.tcl`](scripts/create_mm_bd.tcl) | Zynq PS (FCLK 125 MHz), 2 AXI DMAs on HP0 / HP2, 3 BRAMs of 512 × 128 bit, interconnect |

**How the matrix engine stays busy**

- **Outer product instead of systolic shifting.** Every clock the array receives one column
  of A and one row of B (8 + 8 values) and every PE computes `acc += a[i] · b[j]`. Each
  value is broadcast to a whole PE row or column, so a single 128-bit BRAM row per matrix
  and clock keeps all 64 PEs busy, with no per-PE buffers.
- **Transpose on the fly.** The BRAMs store rows. The transpose writes 8 rows into one
  register bank while it reads columns from the other, so after an 8-clock start-up it
  delivers one column per clock. It is bypassed when A is stored transposed (flag `TA`).
- **Shadow registers.** The 64 finished sums are copied out in one clock, so the next tile
  computes while the previous one is written back.
- **Two DMAs and ping/pong halves.** A and B load at the same time over separate HP ports,
  and the next block loads into one half of a BRAM while the program works on the other.

Register map, instruction encoding, exceptions and timing: [`docs/DESIGN.md`](docs/DESIGN.md).

## Instruction set

```
 31    28 27    24 23      16 15       8 7        0
+--------+--------+----------+----------+----------+
|  OPC   | FLAGS  |    RD    |   RS1    |   RS2    |    memory operand = {MEM[1:0], SLOT[5:0]}
+--------+--------+----------+----------+----------+    MEM 0 = A, 1 = B, 2 = C;  SLOT = BRAM row / 8
```

| Instruction | Operation |
|---|---|
| `CFG m, n, k` | set the matrix / vector block size |
| `MMUL c, a, b` | C = A · B on all 64 PEs |
| `MOV dst, src, n` | copy n × 8 rows between Matrix A, B and C inside the PL, one row per clock |
| `VADD`, `VSUB`, `VMUL` | element-wise d = x + y, x − y, x · y on PE row 0, 8 values per clock |
| `SETS s`, `VAXPY d, x, y` | d = s · x + y |
| `VSHIFT d, s, k` | d = s shifted by k values: builds the tap-delay matrix of an FIR / LMS filter on chip |
| `LOOP count, end` | repeat up to address `end`, `count` times; 4 nesting levels |
| `WAIT ev, timeout` | wait for an event, e.g. "the DMA has finished loading Matrix A" |
| `SIGNAL n` | interrupt the ARM and keep running, e.g. "this BRAM half is free" |
| `END` | stop and interrupt the ARM |

Flags: `Q15` (round, shift by 15, saturate), `TA` (A stored transposed), `PP` (switch to the
other BRAM half on every second loop pass). An all-zero word traps; bad operands, sizes,
loop nesting or a `WAIT` timeout stop the program with an exception cause and address.

Programs are written in C with the macros of [`sw/simd_isa.h`](sw/simd_isa.h) and run
through the driver [`sw/simd_drv.h`](sw/simd_drv.h):

```c
static const uint32_t prog[] = {
    I_CFG(16, 16, 16),
    I_MMUL(F_Q15, 0, 0, 0),            /* C[0]   = A[0] * B[0]                  */
    I_MOV(MEM_B, 256, MEM_C, 0, 32),   /* B[256] <- C[0]: the result stays on chip */
    I_MMUL(F_Q15, 64, 0, 256),         /* C[64]  = A[0] * B[256] = A * (A * B)  */
    I_END()
};

simd_init();
simd_load(SIMD_MAT_A, A, 32, 0);        /* 16 x 16 int16 = 32 BRAM rows          */
simd_load(SIMD_MAT_B, B, 32, 0);
simd_prog_load(prog, sizeof prog / sizeof prog[0]);
simd_prog_run(1000);                    /* one interrupt at END, timeout in µs   */
simd_unload(C, 32, 64);
```

## Applications

### Block-LMS adaptive filter ([`sw/lms`](sw/lms/README.md))

An 8-tap adaptive FIR filter, updated once per block of 64 samples. Error, gradient and
weight update are matrix products, and the loop over all 100 blocks runs as **one
program**: `WAIT` for the DMA, `VSHIFT` builds the 8 shifted copies of the input on chip,
`MMUL` and `MOV` compute the update, and `SIGNAL` hands the free BRAM half back to the ARM,
which only copies 136 new samples per block.

| Flow | Time per block | vs ARM |
|---|---:|---:|
| ARM only | 10.59 µs | 1.00× |
| ARM starts every multiply (register mode) | 59.33 µs | 0.18× |
| one program per block (`MOV` keeps r, g, w on chip) | 40.36 µs | 0.26× |
| all blocks from one start (`LOOP`, `WAIT`, `SIGNAL`, ping/pong) | 23.27 µs | 0.45× |
| **+ data matrix built on chip (`VSHIFT`)** | **5.59 µs** | **1.90×** |

### Adaptive beamforming ([`sw/bf`](sw/bf/README.md))

Complex Block-LMS for an 8-antenna array with up to **8 beams learned at the same time**:
one beam per PE column, so every `MMUL` uses all 64 PEs. It runs on the same bitstream,
software only.

| Scene (150 blocks of 32 snapshots) | Beams | ARM only | Accelerator | Speed-up | SINR after adaptation |
|---|---:|---:|---:|---:|---|
| 1 user + 1 jammer | 1 | 19.89 µs | 6.89 µs | 2.9× | 29.0 dB |
| 4 users + 1 jammer | 4 | 72.24 µs | 6.89 µs | 10.5× | 28.4–28.7 dB |
| 8 users | 8 | 140.78 µs | 6.89 µs | **20.4×** | 28.3–28.8 dB |

The accelerator time does not depend on the number of beams (850 PL cycles per block), so
the speed-up grows with it. All seven board cases are in [`sw/bf/README.md`](sw/bf/README.md).

<p align="center">
  <img src="sw/bf/results/fig_learning.png" alt="Learning curve: board and model" width="49%">
  <img src="sw/bf/results/fig_patterns.png" alt="Beam patterns from the board weights" width="49%">
</p>

## Getting started

**Requirements:** Vivado / Vitis 2020.1 · Digilent **Zybo** (original, xc7z010clg400-1) ·
Python 3 with `numpy` (`matplotlib` for plots, `scipy` only for `.mat` input) · optionally
gcc for the PC model.

### 1. Hardware

Use the prebuilt design: create a Vitis platform from
[`hw/mm_system_v28.xsa`](hw/mm_system_v28.xsa) (bitstream included), or program
[`hw/mm_system_v28.bit`](hw/mm_system_v28.bit). Set jumper **JP5 to JTAG**; the UART runs
at 115200 baud.

To rebuild it, clone the repository to a path **without spaces** and run in the Vivado Tcl
console:

```tcl
source C:/SIMD-Processor/scripts/create_mm_project.tcl   ;# project and block design
source C:/SIMD-Processor/scripts/run_all_tests.tcl       ;# 8 testbenches, prints a summary
source C:/SIMD-Processor/scripts/build_bitstream.tcl     ;# bitstream, mm_system.xsa, reports
```

The scripts use the original Zybo board files from [`boards/`](boards/); for a Zybo Z7-10
run `set mm_board zybo-z7-10` first.

### 2. Software

In Vitis, create an empty application on the platform, add **one** program with a `main()`
and the files it needs, build with **-O2** and launch it on the hardware.

| Program | What it shows | Also add (from `sw/`) |
|---|---|---|
| [`test_8x8.c`](sw/test_8x8.c) | four small multiplies with printed matrices (start here) | `mm_accel.h` |
| [`main.c`](sw/main.c) | 64×64×64 timing step by step, ping/pong overlap of 8 jobs | `mm_accel.h` |
| [`test_irq.c`](sw/test_irq.c) | interrupt-driven driver | driver: `simd_drv.c`, `simd_drv.h`, `mm_accel.h` |
| [`test_prog.c`](sw/test_prog.c) | program mode: instructions, loops, streams, every exception (31 tests) | driver + `simd_isa.h` |
| [`test_vec.c`](sw/test_vec.c) | vector instructions on 512 and 4,096 values | driver + `simd_isa.h` |
| [`lms/lms_prog.c`](sw/lms/lms_prog.c) | Block-LMS, all flows compared | driver + `simd_isa.h` + `lms/lms_data.h` |
| [`bf/bf_prog.c`](sw/bf/bf_prog.c) | adaptive beamforming | driver + `simd_isa.h` + `bf/bf_data.h` |
| [`demo8/`](sw/demo8/) | one 8×8 multiply / an 8-tap LMS with hand-written data | `mm_accel.h` |

[`vitis_src/`](vitis_src/) holds ready-to-import application folders (8-tap and 16-tap
Block-LMS, 32×32×32 timing). The data headers are generated by `gen_lms_data.py` and
`gen_bf_data.py`, which can also read MATLAB / SDR captures.

### 3. Without a board

[`sw/host`](sw/host/README.md) models the accelerator at instruction level, so the board
programs compile unchanged with gcc on a PC:

```sh
gcc -O2 -Isw/host/include -Isw -Isw/bf sw/bf/bf_prog.c sw/host/simd_host.c -o bf_host
./bf_host
```

### 4. One-command beamforming demo

`demo\run_demo.bat` generates the antenna data, builds the program with the Vitis gcc,
runs it on the board, checks it bit-exact against Python and plots the results, without
the Vitis IDE. See [`demo/DEMO_STEPS.md`](demo/DEMO_STEPS.md).

**Notes:** use the *original* Zybo board preset (the Zybo Z7-10 preset corrupts DDR on
these boards), keep JP5 on JTAG (otherwise the board boots from its SD card), and build
with -O2 (the Debug default -O0 makes the ARM about 7× slower, which would inflate every
speed-up).

## Verification

The same numbers must come out of every layer:

| Layer | What | Result |
|---|---|---|
| RTL simulation (Vivado xsim) | 8 self-checking testbenches against integer models ([`tb/`](tb/)) | **25,037 checks, all pass** |
| C model ([`sw/host`](sw/host/README.md)) | instruction-level model of the RTL; runs the board programs unchanged, in two PL / ARM orders to expose ping/pong races | LMS and beamforming bit-exact |
| Board | every program checks the hardware against the ARM (and the Python model) and prints PASS / FAIL over UART | all tests pass |

| Testbench | Checks | | Testbench | Checks |
|---|---:|---|---|---:|
| `tb_mm_transpose_feed` | 363 | | `tb_mm_axis_unloader` | 237 |
| `tb_mm_pe_array` | 256 | | `tb_mm_axil_regs` | 76 |
| `tb_mm_writeback` | 44 | | `tb_mm_accel_system` | 9,199 |
| `tb_mm_axis_loader` | 149 | | `tb_mm_prog_system` | 14,713 |

Logs: [`results/sim/`](results/sim/) (simulation), [`results/board_v28/`](results/board_v28/)
and [`sw/bf/results/`](sw/bf/results/) (board, UART).

## Implementation

Vivado 2020.1, xc7z010clg400-1 (reports in [`results/impl/`](results/impl/)):

| Clock | WNS | WHS | LUTs | Registers | BRAM tiles | DSP48 | On-chip power |
|---|---|---|---|---|---|---|---|
| 125 MHz | +0.133 ns | +0.019 ns | 13,611 (77 %) | 20,789 (59 %) | 19.5 (33 %) | 64 (80 %) | 2.02 W |

## Repository layout

```
rtl/        Verilog of the accelerator (10 modules)
tb/         self-checking testbenches and bus models
scripts/    Vivado project, block design, bitstream and test scripts
boards/     Digilent board files (original Zybo, Zybo Z7-10)
hw/         prebuilt hardware: mm_system_v28.xsa / .bit (final), earlier XSAs
sw/         bare-metal software for the ARM
  simd_drv.c/.h   interrupt-driven driver: DMA, programs, events
  simd_isa.h      instruction encoding macros
  mm_accel.h      register map and DMA helpers
  test_*.c        board tests;  main.c: matrix-multiply benchmark
  lms/            Block-LMS adaptive filter
  bf/             adaptive beamforming (8 antennas, up to 8 beams)
  demo8/          8×8 demos with hand-written data
  host/           C model of the accelerator (board programs on a PC)
vitis_src/  ready-to-import Vitis application folders
demo/       one-command beamforming demo without the Vitis IDE
results/    simulation logs, implementation reports, board UART logs
docs/       architecture diagrams, design reference, final report (PDF)
```

## Development steps

Each step added one feature and had to pass simulation, meet timing at 125 MHz and pass on
the board before the next one started. The full story, with the bottleneck behind each step,
is in [`FINAL.md`](FINAL.md).

| Step | Added | Effect |
|---|---|---|
| v1 (tag `v1`) | 8×8 Cannon array, 1 DMA, 100 MHz | 64×64×64 19.5× faster than the ARM |
| v2 | outer-product array, on-the-fly transpose, shadow registers, 2 DMAs, 125 MHz | 34× faster, 99.3 % PE utilisation |
| v2.1 – v2.2 | interrupt-driven driver; program mode with its own instruction set | 8 small multiplies 3.3× faster |
| v2.4 – v2.5 | on-chip `MOV`; vector instructions on PE row 0 | LMS 58.4 → 39.9 µs/block |
| v2.7 | `LOOP`, `WAIT`, `SIGNAL`, ping/pong streaming | all blocks from one start: 23.3 µs/block |
| v2.8 | `VSHIFT` and a timing fix | **LMS 5.59 µs/block (1.9× the ARM)** |
| beamforming | complex Block-LMS, one beam per PE column (software only) | **20.4× the ARM** with 8 beams |

## Documentation

| Document | Contents |
|---|---|
| [`FINAL.md`](FINAL.md) | final record: approach, development steps, all results, how to reproduce |
| [`docs/DESIGN.md`](docs/DESIGN.md) | design reference: data path, register map, instruction set, timing |
| [`docs/SIMD_Processor_Final_Report.pdf`](docs/SIMD_Processor_Final_Report.pdf) | group report |
| [`sw/lms/README.md`](sw/lms/README.md) | Block-LMS: maths, data generation, flows |
| [`sw/bf/README.md`](sw/bf/README.md) | beamforming: maths, program, board results, own data |
| [`sw/host/README.md`](sw/host/README.md) | the C model of the accelerator |
| [`demo/DEMO_STEPS.md`](demo/DEMO_STEPS.md) | running the beamforming demo |

**Limits and next steps:** a single LMS filter uses only 1 of the 8 PE columns
(beamforming shows the remedy: 8 channels at once); about 10 cycles of fetch, decode and
check per instruction matter on small blocks; `MTRANS`, accumulate-into-C and a demo
with live RF samples are not implemented (the input path for recorded samples is ready).
