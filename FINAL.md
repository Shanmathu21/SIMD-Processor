# SIMD Processor on Zynq-7010: final version (v2.8)

This page is the final record of the project: what was built, how we got there,
how it was tested, the measured results, how to reproduce everything, and how the
Git branches will be consolidated. The detailed design reference (register map,
instruction set, data path) stays in [`README.md`](README.md).

`main` holds the final state (v2.8), fast-forwarded from branch `v2.8-final` on
2026-11-26 (see [Branch plan](#7-branch-plan)).

## 1. Final design at a glance

| | |
|---|---|
| Board / chip | original Digilent Zybo, xc7z010clg400-1 (ARM Cortex-A9 + PL) |
| Tools | Vivado / Vitis 2020.1 |
| Hardware | 8×8 array of 64 DSP48 PEs (outer product), 3 BRAM matrices (A, B, C) with ping/pong halves, 2 AXI DMAs (HP0, HP2), program controller with its own instruction set, PE row 0 reused as 8 vector lanes |
| Instruction set | 14 instructions: `CFG`, `MMUL`, `END`, `MOV`, `SETS`, `VADD`, `VSUB`, `VMUL`, `VAXPY`, `LOOP`, `WAIT`, `SIGNAL`, `VSHIFT` (+ `TRAP` on a zero word); flags Q15, TA, PP |
| Clock | 125 MHz, timing met (WNS +0.133 ns, WHS +0.019 ns) |
| Resources | 13,611 LUTs (77%), 20,789 registers (59%), 19.5 BRAM tiles (33%), 64 DSP48 (80%), 2.02 W on-chip |
| Bitstream | [`hw/mm_system_v28.bit`](hw/mm_system_v28.bit), XSA for Vitis [`hw/mm_system_v28.xsa`](hw/mm_system_v28.xsa) |

**Headline results (all measured on the board, all bit-exact against the ARM):**

| Workload | Accelerator | ARM alone (-O2) | Speed-up |
|---|---|---|---|
| Matrix multiply 64×64×64 (load + compute + unload) | 59.40 µs | 2,064 µs | **34.8×** |
| Block-LMS, 8 taps, 64 samples per block | 5.59 µs/block | 10.59 µs/block | **1.9×** |
| Adaptive beamforming, 8 antennas, 4 beams | 6.89 µs/block | 72.24 µs/block | **10.5×** |
| Adaptive beamforming, 8 antennas, 8 beams | 6.89 µs/block | 140.78 µs/block | **20.4×** |

## 2. Our approach

### Goal

A SIMD co-processor for signal processing on the Zybo: the ARM loads a small
program once, the accelerator runs whole blocks of work by itself (matrix
products, vector operations, adaptive filters), and the DMA streams new samples
in the background. The test applications are Block-LMS and adaptive beamforming,
checked bit-exact against an ARM implementation and a Python model.

### Method

1. **One step at a time.** Each version adds one feature. It must pass RTL
   simulation, meet timing at 125 MHz and pass on the board before the next
   version starts. Every version is kept in Git history with its results.
2. **Bit-exact everywhere.** All arithmetic is integer / Q15 with defined
   rounding and saturation, so the hardware, the ARM reference, the Python model
   and the C model of the accelerator must give *identical* numbers, not just
   close ones. A single differing bit is a failure.
3. **Measure, then remove the bottleneck.** After each board test we measured
   where the time goes (ARM, DMA, interrupts, PL) and designed the next version
   against the largest part.
4. **Reuse hardware.** The xc7z010 has 80 DSPs and the array uses 64. Instead of
   adding DSPs, new features reuse the array (vector lanes on PE row 0) and the
   BRAMs (on-chip `MOV`, `VSHIFT`).

### Steps and why each one was taken

| Version | What was added | Why (bottleneck before) | Measured effect |
|---|---|---|---|
| v1 (tag `v1`) | 8×8 Cannon array, 1 DMA, 100 MHz | starting point | 64³ 19.5× faster than the ARM |
| **v2** | outer-product array, double-buffered transpose, shadow registers, 2 DMAs, 125 MHz | Cannon needed LUTRAM and pre-skew; one DMA loaded A and B one after the other | 64³ in 59.4 µs, **34× ARM**, 99.3% PE use, fewer LUTs than v1 |
| v2.1 | interrupt-driven driver | ARM polled the hardware | 2.94 µs overhead per multiply, ARM free meanwhile |
| v2.2 | program mode: instruction memory, decoder, exceptions | ARM wrote registers between every small multiply | 8 small multiplies 3.3× faster (1 interrupt instead of 8) |
| v2.4 | `MOV`: copy rows between A, B, C on chip | LMS results went to DDR and back between steps | LMS 58.4 → 39.9 µs/block |
| v2.5 | vector instructions on PE row 0 (8 lanes, no extra DSPs) | element-wise steps needed the ARM | 8 values per clock; matrix speed unchanged |
| v2.7 | `LOOP`, `WAIT`, `SIGNAL`, ping/pong `PP`, DMA events | ARM started every block (program load, start, interrupt) | all blocks from **one RUN**: LMS 23.3 µs/block |
| **v2.8** | `VSHIFT` (shifted copies on chip) + timing fix | ARM built the 2 KB LMS data matrix every block | **LMS 5.59 µs/block, 1.9× ARM**; DMA 272 B instead of 2 KB per block |
| beamforming (software only) | complex Block-LMS for 8 antennas, one beam per PE column | LMS uses only 1 of 8 PE columns | **20.4× ARM** with 8 beams, same bitstream |

Two side branches were tried and are kept only as history:
- `dev` has a different v2.5 (a separate 8-DSP vector unit). We chose the PE-row-0
  lanes instead: same speed, no extra DSPs, and the 16 DSPs left free stay
  available. The `dev` v2.5 was never board-tested.
- The v2.7 loop logic was written on `dev` and ported onto the PE-row v2.5
  (commit 0b6597a), where it was tested.

### Hardware / software split (final)

| Work | Hardware (PL) | Software (ARM) |
|---|---|---|
| Load data | 2 DMAs, overlapped with compute (BRAM ping/pong) | starts the DMA, refills a half when `SIGNAL` says it is free |
| Wait for data | `WAIT` on the DMA event | – |
| Build data matrices | `VSHIFT`, `MOV` | – |
| Multiply / accumulate / round / saturate | 64 PEs (`MMUL`) | – |
| Element-wise vector maths | PE row 0 (`VADD`, `VSUB`, `VMUL`, `VAXPY`) | – |
| Loop over blocks | `LOOP` | – |
| Read results | DMA | once, at the end (or every N blocks for monitoring) |

The PL is now the limit (for example 850 PL cycles per beamforming block), not
the ARM or the DMA: the stream takes only about 0.09 µs per block more than the
PL compute itself.

## 3. How it was tested

Three independent layers, and the same numbers must come out of all of them:

| Layer | What | Where |
|---|---|---|
| RTL simulation | 8 self-checking testbenches, Vivado 2020.1 xsim, results compared with integer models inside the testbenches | `tb/`, results in [`results/sim/`](results/sim/) |
| C model of the accelerator (PC) | instruction-level model built from the RTL rules; runs the board programs unchanged with gcc, in two extreme orders (PL ahead / ARM ahead) to catch ping/pong races | `sw/host/` |
| Board | every program checks the hardware against an ARM reference (and the Python model for LMS and beamforming) and prints PASS/FAIL and timings over UART | `sw/`, logs in [`results/board_v28/`](results/board_v28/) and [`sw/bf/results/`](sw/bf/results/) |

## 4. Final results

### 4.1 RTL simulation (final RTL, re-run 2026-11-26)

| Testbench | Checks | Result |
|---|---|---|
| `tb_mm_transpose_feed` | 363 | PASS |
| `tb_mm_pe_array` | 256 | PASS |
| `tb_mm_writeback` | 44 | PASS |
| `tb_mm_axis_loader` | 149 | PASS |
| `tb_mm_axis_unloader` | 237 | PASS |
| `tb_mm_axil_regs` | 76 | PASS |
| `tb_mm_accel_system` | 9,199 | PASS |
| `tb_mm_prog_system` (tests 1–20, incl. test 20: beamformer stream, 8 beams) | 14,713 | PASS |
| **Total** | **25,037** | **all PASS** |

### 4.2 Implementation (v2.8, Vivado 2020.1)

| Clock | WNS | WHS | LUTs | Registers | BRAM | DSP48 | Power |
|---|---|---|---|---|---|---|---|
| 125 MHz | +0.133 ns | +0.019 ns | 13,611 (77%) | 20,789 (59%) | 19.5 (33%) | 64 (80%) | 2.02 W |

All user timing constraints are met. Reports: [`results/impl/`](results/impl/).

### 4.3 Board tests (v2.8 bitstream, original Zybo, -O2)

| Program | Result | Key numbers |
|---|---|---|
| `sw/test_8x8.c` | 4/4 PASS | 35 cycles |
| `sw/main.c` | PASS (0 of 4,096 wrong) | 64³: 59.40 µs total, 4,123 compute cycles, ARM 2,064 µs (34.8×); ping/pong 11.77 µs/job |
| `sw/test_prog.c` | 31/31 PASS | program mode, `MOV`, loops, streams, exceptions, `VSHIFT` |
| `sw/test_vec.c` | 8/8 PASS | 512 values in 85 cycles, 4,096 in 533 |
| `sw/lms/lms_test.c` | bit-exact | v2 flow 51.52 µs/block |
| `sw/lms/lms_prog.c` | all 4 flows bit-exact vs ARM and Python | see 4.4 |
| `sw/bf/bf_prog.c` | 7/7 cases bit-exact vs ARM and Python | see 4.5 |

### 4.4 Block-LMS (8 taps, 64 samples per block, 100 blocks)

| Flow | Time per block | vs ARM |
|---|---|---|
| ARM only | 10.59 µs | 1.00× |
| v2: ARM starts every step | 59.33 µs | 0.18× |
| v2.4: one program per block (`MOV`) | 40.36 µs | 0.26× |
| v2.7: all blocks from one RUN | 23.27 µs | 0.45× |
| **v2.8: + data matrix built on chip (`VSHIFT`)** | **5.59 µs** | **1.90×** |

### 4.5 Adaptive beamforming (8 antennas, 150 blocks per case)

Every case passes all four checks: ARM vs Python, one program per block (150/150
blocks equal to the ARM), stream (final weights equal to the ARM), final weights
equal to the Python model.

| Case | Beams | Snapshots/block | ARM only | Stream (one RUN) | Speed-up | PL cycles | SINR out |
|---|---|---|---|---|---|---|---|
| 1 user + jammer | 1 | 32 | 19.89 µs | 6.89 µs | 2.9× | 850 | 29.0 dB |
| 4 users + jammer | 4 | 8 | 22.42 µs | 4.57 µs | 4.9× | 562 | 28.2–28.5 dB |
| 4 users + jammer | 4 | 16 | 37.75 µs | 5.34 µs | 7.1× | 658 | 28.5–28.6 dB |
| 4 users + jammer | 4 | 24 | 59.04 µs | 6.12 µs | 9.6× | 754 | 28.5–28.7 dB |
| 4 users + jammer (default) | 4 | 32 | 72.24 µs | 6.89 µs | 10.5× | 850 | 28.4–28.7 dB |
| **8 users** | **8** | 32 | 140.78 µs | **6.89 µs** | **20.4×** | 850 | **28.3–28.8 dB** |
| 8 users + jammer | 8 | 32 | 140.81 µs | 6.89 µs | 20.4× | 850 | 1.4–24.4 dB |

The PL time does not depend on the number of beams, so the speed-up grows with
it. The last row has 9 sources but 8 antennas can null only 7, so some beams
cannot reach a high SINR; the board is still bit-exact with the model there.
Figures (learning curve, beam patterns, constellations) of the default case:
[`sw/bf/results/`](sw/bf/results/).

## 5. How to reproduce

### Use the prebuilt hardware

- Program the FPGA with [`hw/mm_system_v28.bit`](hw/mm_system_v28.bit), or create
  a Vitis platform from [`hw/mm_system_v28.xsa`](hw/mm_system_v28.xsa) (bitstream included).
- Board: **original Zybo** preset (the Zybo Z7-10 preset corrupts DDR on these
  boards), jumper **JP5 on JTAG**, UART 115200 baud.

### Rebuild the hardware

Clone to a path **without spaces** (Vivado passes some paths unquoted), then in
the Vivado 2020.1 Tcl console:

```tcl
# optional: build into a new folder instead of <root>/vivado
# set mm_proj_dir C:/SIMD-Processor/vivado_new
source C:/SIMD-Processor/scripts/create_mm_project.tcl
source C:/SIMD-Processor/scripts/run_all_tests.tcl     ;# 8 testbenches, prints a summary
source C:/SIMD-Processor/scripts/build_bitstream.tcl   ;# writes mm_system.xsa, timing.txt, utilization.txt
```

`create_mm_project.tcl` refuses to run if the project folder already exists, so a
tested project is never overwritten.

### Run the software

In Vitis 2020.1: platform from the XSA, an **empty application**, add **one**
program with a `main()` plus `sw/simd_drv.c`, `sw/simd_drv.h`, `sw/simd_isa.h`,
`sw/mm_accel.h` (and the program's data header), build with **-O2**, launch on
hardware. Per-application notes: [`sw/bf/README.md`](sw/bf/README.md) (beamforming,
plots, MATLAB/SDR input), [`sw/host/README.md`](sw/host/README.md) (running the
programs on a PC without the board).

## 6. Where things are

| Path | Contents |
|---|---|
| `rtl/` | Verilog of the accelerator (PE array, transpose, write-back, loaders, program controller, vector unit, AXI-Lite registers) |
| `tb/` | testbenches and bus models |
| `scripts/` | Vivado project, block design, bitstream and test scripts |
| `boards/` | Digilent board files (original Zybo and Zybo Z7-10) |
| `hw/` | prebuilt XSA files (v2.2, v2.5, **v2.8**) and the v2.8 bitstream |
| `sw/` | driver, ISA header, board tests, `lms/` (Block-LMS), `bf/` (beamforming), `host/` (C model) |
| `results/sim/` | final xsim logs of all 8 testbenches + summary |
| `results/impl/` | v2.8 timing, utilization and power reports |
| `results/board_v28/` | UART logs of the v2.8 board tests |
| `sw/bf/results/` | UART logs of the 7 beamforming cases + figures |
| `docs/` | block diagrams and the group report `SIMD_Processor_Final_Report.pdf` |
| `demo/` | one-command beamforming demo without the Vitis IDE: `run_demo.bat` / `run_demo.ps1` (data → build → board → check → plots), `DEMO_STEPS.md`, the demo guide `Beamforming_Demo_Guide.pdf`, a copy of the BSP |

## 7. Branch plan

Branches (2026-11-26):

| Branch | Contents | Status |
|---|---|---|
| **`main`** | **final v2.8** (fast-forwarded from `v2.8-final`) | **final** |
| `v2.8-final` | same commits as `main` | can be deleted |
| `dev` | v2.4 + a different v2.5 (separate 8-DSP vector unit) + v2.7 | not board-tested; not used in the final design |
| `v2.5-pe-row` | v2.5 (PE-row lanes) → v2.7 → v2.8 → beamforming | already deleted on GitHub; all its commits are in `main` |
| tag `v1` | v1 (Cannon) | kept |

Done: `v2.8-final` merged into `main` (fast-forward, no conflicts).

Still open, once the team agrees:

1. Tag the final version: `v2.8`.
2. Keep the untested `dev` work as a tag before deleting the branch, so nothing is
   lost: `archive/dev-v2.5-8dsp` (points at 47bdf95).
3. Delete `dev` and `v2.8-final`; `main` is then the only branch.

```bash
git tag v2.8 origin/main && git push origin v2.8
git tag archive/dev-v2.5-8dsp origin/dev && git push origin archive/dev-v2.5-8dsp
git push origin --delete dev v2.8-final
```

## 8. Limits and possible next steps

- One LMS filter uses only 1 of the 8 PE columns. Beamforming shows the fix: 8
  channels at once give 8× the work in the same PL time.
- About 10 cycles of fetch / decode / check per instruction matter on small
  blocks; larger instructions (one `VSHIFT` for all taps) would cut LMS from ~690
  to ~580 cycles per block.
- Not implemented: `MTRANS` and the ACC flag (accumulate into C), LMS in natural
  form with the vector lanes, and a demo with real RF samples (the input flow is
  ready: `gen_bf_data.py --from-file` reads MATLAB / SDR captures).
