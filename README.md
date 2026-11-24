# SIMD Matrix-Multiply Accelerator on Zynq-7010 (Zybo)

An 8×8 systolic **matrix-multiply co-processor** for the Xilinx Zynq-7010, built as a
Vivado block design and driven from bare-metal ARM software in Vitis.

The ARM keeps matrices **A** and **B** in DDR. An AXI DMA streams them into on-chip
BRAM, the accelerator computes **C = A · B** on 64 DSP multipliers, and the DMA writes C
back to DDR. All commands come from software through AXI-Lite registers.

This is the first implementation of our SIMD Block-LMS co-processor architecture:
the **matrix-multiply datapath only**. There is no instruction memory or decoder in
hardware yet; the ARM gives every command.

| | |
|---|---|
| **Board** | Digilent **Zybo** (original, xc7z010clg400-1). Zybo Z7-10 also supported, see [Choosing the board](#choosing-the-board) |
| **Tools** | Vivado 2020.1, Vitis 2020.1 |
| **Data** | 16-bit signed (int16 or Q15), 48-bit accumulators |
| **Sizes** | M, N, K any multiple of 8 up to 64 (one 64×64 matrix fills a BRAM) |
| **Clock** | 100 MHz, timing met (WNS +0.192 ns, WHS +0.017 ns) |
| **Status** | ✅ all 6 testbenches pass · ✅ runs on the board: `test_8x8` passes 4 / 4 |

---

## Contents
- [How it works](#how-it-works)
- [Blocks](#blocks)
- [Repository layout](#repository-layout)
- [Quick start](#quick-start)
- [Choosing the board](#choosing-the-board)
- [Register map](#register-map)
- [Using it from software](#using-it-from-software)
- [Verification](#verification)
- [Performance and resources](#performance-and-resources)
- [Troubleshooting](#troubleshooting)
- [Limits and next steps](#limits-and-next-steps)

---

## How it works

```mermaid
flowchart LR
    subgraph PS["Zynq PS (ARM Cortex-A9)"]
        SW["Vitis app<br/>test_8x8.c / main.c"]
        DDR[("DDR<br/>A, B, C buffers")]
    end
    subgraph PL["Programmable logic"]
        REGS["ctrl_regs<br/>AXI-Lite registers"]
        DMA["AXI DMA<br/>128-bit streams"]
        LD["stream_loader"]
        BA[("Matrix A BRAM")]
        BB[("Matrix B BRAM")]
        SEQ["sequencer"]
        LUT["lutram_pingpong<br/>per-PE LUTRAM"]
        PE["pe_array_8x8<br/>64 DSP MACs"]
        WB["write_back<br/>round, saturate"]
        BC[("Matrix C BRAM")]
        UL["stream_unloader"]
    end
    SW -- "GP0: commands" --> REGS
    DDR -- "HP0 read" --> DMA -- "MM2S" --> LD --> BA & BB
    REGS -- "start, sizes" --> SEQ
    BA & BB --> SEQ --> LUT -- "fire: 64 A + 64 B<br/>in one clock" --> PE --> WB --> BC
    BC --> UL -- "S2MM" --> DMA -- "HP0 write" --> DDR
    REGS -- "IRQ" --> PS
```

One multiply, step by step:

1. **Load.** Software points the DMA at A in DDR. `stream_loader` writes the 128-bit
   stream (8 values per beat) into Matrix A BRAM, one row per beat. The same is done for B.
2. **Start.** Software writes M, N, K, the BRAM base rows and `START`. `ctrl_regs` checks
   the sizes first and refuses bad ones.
3. **Fill LUTRAM.** For each 8×8 tile the `sequencer` reads 8 rows of A and 8 rows of B
   and writes them into the per-PE LUTRAMs, already pre-skewed in Cannon order. The
   skew is fixed wiring, so it costs no clock cycles.
4. **Fire and compute.** In **one clock** all 64 PEs load Reg A and Reg B from LUTRAM.
   Then for 8 clocks every PE does a multiply-accumulate while A shifts right and
   B shifts down (with wrap-around). Meanwhile the next K tile is loaded into the
   other LUTRAM slot (ping/pong), so the array never waits for data.
5. **Write back.** After the last K step the 8 accumulator rows go through
   `write_back` (optional Q15 round and `>>15`, saturate to 16 bits) into Matrix C BRAM.
6. **Unload.** Software starts the DMA receive, then `UNLOAD_ROWS`; `stream_unloader`
   streams C back to DDR.

Bigger matrices are split into 8×8 output tiles automatically; K is accumulated
inside the PEs (output-stationary).

## Blocks

Every function is its own block in the Vivado block design, next to Xilinx IP.

| Block in the BD | Source | What it does |
|---|---|---|
| `processing_system7_0` | Xilinx IP | ARM, DDR controller, GP0 (control) and HP0 (data) ports |
| `axi_dma_0` | Xilinx IP | DDR ⇄ AXI-Stream, 128-bit, simple (non-SG) mode |
| `ps7_0_axi_periph`, `axi_smc` | Xilinx IP | AXI Interconnect (GP0) and SmartConnect (HP0) |
| `bram_matrix_a/b/c` | Xilinx IP | Block Memory Generator, 512 rows × 128 bits each |
| `ctrl_regs` | [rtl/mm_axil_regs.v](rtl/mm_axil_regs.v) | AXI-Lite registers, size checks, cycle counter, IRQ |
| `stream_loader` | [rtl/mm_axis_loader.v](rtl/mm_axis_loader.v) | DMA stream → Matrix A or B BRAM |
| `sequencer` | [rtl/mm_tile_ctrl.v](rtl/mm_tile_ctrl.v) | tiling loops, BRAM addresses, LUTRAM fill, fire/shift, write-back control |
| `lutram_pingpong` | [rtl/mm_lutram_buf.v](rtl/mm_lutram_buf.v) | per-PE distributed RAM, ping/pong slots, Cannon pre-skew |
| `pe_array_8x8` | [rtl/mm_pe_array.v](rtl/mm_pe_array.v), [rtl/mm_pe.v](rtl/mm_pe.v) | 8×8 MACs (one DSP48 each), A → right, B ↓ down |
| `write_back` | [rtl/mm_writeback.v](rtl/mm_writeback.v) | Q15 round / shift, saturate, sticky SAT flag |
| `stream_unloader` | [rtl/mm_axis_unloader.v](rtl/mm_axis_unloader.v) | Matrix C BRAM → DMA stream |

## Repository layout

```
rtl/       Verilog, one file per block (used as module references in the BD)
tb/        6 self-checking testbenches + BRAM model + AXI-Lite / AXI-Stream BFMs
scripts/   create_mm_project.tcl   project + sources + block design
           create_mm_bd.tcl        the block design (called by the script above)
           run_all_tests.tcl       runs all testbenches, prints a PASS/FAIL table
           build_bitstream.tcl     synthesis, implementation, bitstream, XSA
           retarget_zybo.tcl       switch an existing project to the original Zybo
sw/        mm_accel.h   register map and mm_wr()/mm_rd() helpers
           test_8x8.c   manual 8x8 test, prints every matrix   (start here)
           main.c       64x64 test with cycle count and ARM speed-up
           lms/         Block-LMS adaptive filter on the accelerator (see below)
boards/    Digilent board files: zybo (original) and zybo-z7-10
hw/        mm_system.xsa  prebuilt hardware (bitstream included) for the original Zybo
```

## Quick start

### 0. Requirements
- Vivado and Vitis **2020.1** (other versions may need small IP-version changes).
- Put the repository on a **short path with no spaces**, for example `C:/SIMD-Processor`.
  Vivado passes board-file paths to its sub-runs without quoting, so a space in the
  path (for example `Chrome downloads`) makes synthesis fail.

### 1. Simulate (no board needed)
In the Vivado Tcl console:
```tcl
source C:/SIMD-Processor/scripts/create_mm_project.tcl
source C:/SIMD-Processor/scripts/run_all_tests.tcl
```
All six lines of the summary must say `RESULT: PASS`.

### 2. Build the hardware
```tcl
source C:/SIMD-Processor/scripts/build_bitstream.tcl
```
This writes `vivado/mm_system.xsa`. Check that the timing summary shows WNS ≥ 0.
To skip the build, use the prebuilt [hw/mm_system.xsa](hw/mm_system.xsa) (original Zybo only).

### 3. Run on the board (Vitis 2020.1)
1. **Board:** set jumper **JP5 to JTAG**, remove the SD card, connect USB to PROG/UART, power on.
2. **File → New → Application Project** → *Create a new platform from hardware (XSA)* →
   pick `mm_system.xsa` → processor `ps7_cortexa9_0`, **standalone**, C → **Empty Application**.
3. Right-click `src` → **Import Sources** → add **`sw/test_8x8.c`** and **`sw/mm_accel.h`**.
   Add only one of `test_8x8.c` / `main.c`, because each has its own `main()`.
4. Build the system project.
5. **Window → Show View → Vitis Serial Terminal** → **+** → the board's
   *USB Serial Port* (see Windows Device Manager → Ports), **115200** baud.
6. Right-click the app → **Run As → Launch on Hardware (Single Application Debug)**.

Expected output (shortened):
```
===== matrix accelerator manual test (8x8) =====
INFO register = 0x4d080200 (expect 0x4d080200)
TEST 1: integer mode, A = 1..64, B = identity (expect C = A)
    DMA A -> BRAM done, LOAD_COUNT = 8 rows (expect 8)
    DMA B -> BRAM done, LOAD_COUNT = 8 rows (expect 8)
    multiply done in 32 clock cycles (saturation: no)
  => PASS (0 of 64 values wrong)
...
===== 4 of 4 tests passed =====
```

## Choosing the board

The Zybo and the Zybo Z7-10 use **the same FPGA chip**, so a design for one builds for
the other without any error. Their **DDR memory is different**, though, and the ARM's
DDR settings come from the board preset. With the wrong preset, the DDR returns
corrupted bits: the program is damaged while it loads, crashes before `main()`, and
the serial terminal stays empty.

| | Original **Zybo** (default) | **Zybo Z7-10** |
|---|---|---|
| JTAG cable name in Vitis | `Digilent Zybo 210279…` | `Digilent Zybo Z7 …` |
| Board label / video ports | "ZYBO", VGA port | "ZYBO Z7", two HDMI ports |
| DDR | MT41K128M16 JT-125, 512 MB, 525 MHz | MT41K256M16 RE-125, 1 GB, 533 MHz |
| Board part | `digilentinc.com:zybo:part0:1.0` | `digilentinc.com:zybo-z7-10:part0:1.2` |

`create_mm_project.tcl` uses the original Zybo. For a Zybo Z7-10, run this first:
```tcl
set mm_board zybo-z7-10
source C:/SIMD-Processor/scripts/create_mm_project.tcl
```
To switch an existing project to the original Zybo, use `scripts/retarget_zybo.tcl`.

## Register map

`ctrl_regs` sits at **0x43C00000** and the AXI DMA at **0x40400000** (from the Address Editor).

| Offset | Name | Access | Meaning |
|---|---|---|---|
| 0x00 | CTRL | W | bit0 = START (self-clearing) |
| 0x04 | STATUS | R | bit0 BUSY, bit1 DONE, bit2 SAT, bit3 ERR, bit4 UNLOAD_BUSY |
| 0x08 | IRQ_EN | RW | bit0 = interrupt on DONE / ERR |
| 0x0C | IRQ_STAT | RW1C | bit0 = pending, write 1 to clear |
| 0x10 | DIM_M | RW | rows of A and C |
| 0x14 | DIM_N | RW | columns of B and C |
| 0x18 | DIM_K | RW | columns of A = rows of B |
| 0x1C | A_BASE | RW | first BRAM row of A |
| 0x20 | B_BASE | RW | first BRAM row of B |
| 0x24 | C_BASE | RW | first BRAM row of C |
| 0x28 | OPTIONS | RW | bit0 Q15 (round, `>>15`), bit1 TA (A stored transposed) |
| 0x2C | LOAD_DEST | RW | 0 = next DMA stream goes to A, 1 = to B |
| 0x30 | LOAD_ADDR | RW | first BRAM row for the next stream (writing it re-arms the loader) |
| 0x34 | LOAD_COUNT | R | rows received since LOAD_ADDR was written |
| 0x38 | UNLOAD_ADDR | RW | first Matrix C BRAM row to send |
| 0x3C | UNLOAD_ROWS | RW | number of rows; writing it starts the C stream |
| 0x40 | CYCLES | R | clock cycles of the last multiply |
| 0x44 | INFO | R | `0x4D080200` = 'M', array size 8, BRAM depth 512 |

`START` is refused (STATUS.ERR = 1, IRQ raised) if a size is 0, not a multiple of 8,
above 255, or a matrix does not fit in its BRAM.

## Using it from software

```c
#include "mm_accel.h"

/* 1. DDR -> BRAM (buffers 16-byte aligned) */
Xil_DCacheFlushRange((UINTPTR)A, bytesA);
mm_wr(MM_LOAD_DEST, 0);  mm_wr(MM_LOAD_ADDR, 0);          /* A -> Matrix A BRAM row 0 */
XAxiDma_SimpleTransfer(&dma, (UINTPTR)A, bytesA, XAXIDMA_DMA_TO_DEVICE);
while (XAxiDma_Busy(&dma, XAXIDMA_DMA_TO_DEVICE)) ;
/* ... same with MM_LOAD_DEST = 1 for B ... */

/* 2. multiply */
mm_wr(MM_DIM_M, M);  mm_wr(MM_DIM_N, N);  mm_wr(MM_DIM_K, K);
mm_wr(MM_A_BASE, 0); mm_wr(MM_B_BASE, 0); mm_wr(MM_C_BASE, 0);
mm_wr(MM_OPTIONS, MM_OPT_Q15);
mm_wr(MM_CTRL, 1);
while (!(mm_rd(MM_STATUS) & MM_ST_DONE)) ;

/* 3. BRAM -> DDR: arm the DMA first, then start the stream */
XAxiDma_SimpleTransfer(&dma, (UINTPTR)C, bytesC, XAXIDMA_DEVICE_TO_DMA);
mm_wr(MM_UNLOAD_ADDR, 0);
mm_wr(MM_UNLOAD_ROWS, M * N / 8);
while (XAxiDma_Busy(&dma, XAXIDMA_DEVICE_TO_DMA)) ;
Xil_DCacheInvalidateRange((UINTPTR)C, bytesC);
```

Rules:
- int16, row-major. One BRAM row holds 8 values, so an M×K matrix takes M·K/8 rows.
- Flush the cache before every DMA send and invalidate after every receive.
- BRAM rows 0–255 and 256–511 can be used as ping/pong: load the next matrices into
  one half while the array computes from the other.

## Verification

### Simulation
Every testbench is self-checking against a bit-exact model and prints `RESULT: PASS/FAIL`.
Results with the Vivado 2020.1 simulator (xsim):

| Testbench | Checks | What it covers |
|---|---|---|
| `tb_mm_pe_array` | 320 | LUTRAM pre-skew, C = A·B, Aᵀ·B (TA), two K steps fired back to back |
| `tb_mm_writeback` | 44 | rounding at ±0.5, saturation at both ends, raw mode, sticky SAT |
| `tb_mm_axis_loader` | 39 | DMA stream into BRAM with random gaps |
| `tb_mm_axis_unloader` | 237 | BRAM to stream with random back-pressure |
| `tb_mm_axil_regs` | 37 | reset values, pulses, IRQ, cycle counter, refused sizes |
| `tb_mm_accel_system` | 6,666 | full path DDR → DMA → BRAM → PE → BRAM → DMA, sizes 8³ … 64³, non-square, TA, pong half, saturation, bad size |

### On the board (original Zybo)
- DDR check over JTAG: 0 errors in 834 writes.
- `test_8x8`: **4 / 4 tests pass**: identity, signed values, Q15, refused size.

## Performance and resources

| Size (M×N×K) | PE-array cycles | PE use |
|---|---|---|
| 8×8×8 | 32 | 25 % |
| 16×16×16 | 121 | 53 % |
| 24×16×32 | 271 | 71 % |
| 64×64×64 | 4,813 (≈ 48 µs at 100 MHz) | 85 % |

Bigger K keeps the array busier, because the ~11 clocks of read-out per output tile
are shared over more MAC clocks.

Utilization on the xc7z010 (whole system, after placement):

| Resource | Used | Available | % |
|---|---|---|---|
| Slice LUTs | 11,240 | 17,600 | 64 % |
| of which LUTRAM | 2,377 | 6,000 | 40 % |
| Registers | 11,558 | 35,200 | 33 % |
| BRAM tiles | 17 | 60 | 28 % |
| DSP48 | 64 | 80 | 80 % |

## Troubleshooting

| Symptom | Cause and fix |
|---|---|
| Serial terminal stays empty | Wrong COM port (pick the *USB Serial Port*, not Bluetooth), or the terminal connected after the program already finished: connect first, then run |
| Program never reaches `main()` / DDR data wrong | Board preset does not match the board. See [Choosing the board](#choosing-the-board) |
| `Cannot reset APU` / random crashes | Jumper **JP5 on SD or QSPI**: the board boots its own image. Set JP5 to **JTAG** |
| "Executables … don't exist" when launching | The app was not built yet, so there is no `.elf`: build first |
| Synthesis: `board_part definition was not found` | Path contains a space, or board files missing: use a short path without spaces |
| `INFO register` is not `0x4d080200` | FPGA not programmed or wrong base address: tick *Program FPGA* in the run configuration |
| `DMA … timeout` | The program prints DMA and accelerator status registers; check buffer alignment (16 B) and sizes (multiples of 16 B) |

## Block-LMS application

[sw/lms/](sw/lms/) runs a Block-LMS adaptive filter where **every multiply-add runs in
the accelerator**; the ARM only arranges samples and starts DMA transfers. Each LMS
step is written as a matrix multiply:

| Step | Maths | On the accelerator |
|---|---|---|
| 1 | r = Xᵀw − d | MMUL (TA): `[X ; dᵀ]ᵀ · [w ; −1]` |
| 2 | g = X r | MMUL, same X already in BRAM |
| 3 | w ← w − μ g | MMUL `[½I ½I −μI] · [w ; w ; g]` |

- Filter length and block length can be any multiple of 8 (for example 64 or 256).
  Blocks longer than 248 are split into sub-blocks automatically.
- `gen_lms_data.py` makes RF test data (BPSK, 16-QAM, tones or noise through a multipath
  channel) or takes your own MATLAB/Python samples, and writes `lms_data.h`.
- Tested on the board: P=8/L=64 and P=16/L=256 are bit-exact with the ARM and Python
  models, and the filter converges to the true channel.

Details and steps: [sw/lms/README.md](sw/lms/README.md).

## Limits and next steps

Current limits:
- One multiply at a time; M, N, K multiples of 8, each matrix ≤ 512 BRAM rows.
- Software polls STATUS; the IRQ line is wired but the sample code does not use it.

Planned (from the full SIMD Block-LMS architecture):
- Instruction memory and decoder, so a whole program (LOOP, address registers) runs in hardware.
- Vector operations (VADD, VSUB, VMUL, VAXPY, DOT) in hardware, so LMS needs fewer DMA round trips.
- Overlap DMA loads with computation using the BRAM ping/pong halves.
- Exception registers (illegal opcode, address out of range) beyond the current size check.
