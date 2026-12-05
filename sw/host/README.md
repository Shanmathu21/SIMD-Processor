# The accelerator as a C model on a PC

`simd_host.c` implements the driver API of `../simd_drv.h` (and the register
reads of `../mm_accel.h`) on a PC, without hardware. The board programs compile
**unchanged** with gcc against the stand-in Xilinx headers in `include/`.
A program and its data layout can then be checked before going to the lab.

```
gcc -O2 -Isw/host/include -Isw -Isw/bf  sw/bf/bf_prog.c  sw/host/simd_host.c -o bf_host
gcc -O2 -Isw/host/include -Isw -Isw/lms sw/lms/lms_prog.c sw/host/simd_host.c -o lms_host
gcc -O2 -Isw/host/include -Isw          sw/test_prog.c    sw/host/simd_host.c -o prog_host
gcc -O2 -Isw/host/include -Isw          sw/test_vec.c     sw/host/simd_host.c -o vec_host
gcc -O2 -Isw/host/include -Isw          sw/test_vec_any.c sw/simd_vec.c sw/host/simd_host.c -o vec_any_host
```
(run from the repository root; with the old MinGW gcc add `-fuse-ld=bfd` if it cannot find `ld`)

## What it models
It follows the RTL:
- **`mm_prog_ctrl.v`:** decoder, operand and size checks with the same
  exception causes and EXC_PC, LOOP stack (4 levels), PP flips (slot XOR 32 on
  odd passes for the memories in the loop's mask), events (4-bit counters, DMA
  loads count as events 6 and 7), WAIT with timeout, SIGNAL, ABORT, PC overflow.
- **`mm_tile_ctrl.v` / `mm_writeback.v`:** BRAM layouts of A, Aᵀ (TA), B and C,
  48-bit sums, Q15 rounding `(acc + 2^14) >> 15`, saturation.
- **`mm_vector_unit.v`:** MOV, VSHIFT, and VADD/VSUB/VMUL/VAXPY with Q15 and saturation.

It does **not** model cycles: the CYCLES values are estimates (within about
10% of the board for LMS and the vector tests). It also does not model the AXI
and DMA timing, the caches or the interrupts. It checks programs and data
layouts; it does not replace the RTL simulation or the board.

## Order of PL and ARM
On the board the program runs at the same time as the ARM. The model runs one
of two extreme orders, chosen with the environment variable `SIMD_HOST_ORDER`:
- `eager` (default): after every ARM action the program runs as far as it can
  (the PL is much faster than the ARM).
- `lazy`: the program only advances while the ARM waits for it, and stops as
  soon as the awaited SIGNAL count is reached (the ARM is much faster than the PL).

A stream that gives the same result in both orders does not depend on timing:
for example, the ARM never overwrites a BRAM half that is still in use.
Example: if `bf_prog.c` signals "half free" right after its `WAIT` (too early),
lazy order gives wrong weights, while eager order still passes.

## Checked against the board
| Program | Board (v2.8 bitstream) | Model, eager and lazy |
|---|---|---|
| `sw/lms/lms_prog.c` | all four flows bit-exact | all four flows bit-exact (same weights as the Python model) |
| `sw/test_vec.c` | 8/8, 83–85 cycles for 512 values | 8/8, 81 cycles (estimate) |
| `sw/test_prog.c` | 31/31 | 30/31: TEST 4h (ABORT in the middle of a long program) needs real concurrency, so it cannot pass here |
| `sw/bf/bf_prog.c` | 7 cases (LC = 8, 16, 24, 32; 1, 4, 8 beams) all bit-exact vs ARM and Python, 850 PL cycles per block at LC = 32 (model estimate 816) | per block 150/150 and stream bit-exact vs ARM and Python, for LC = 8, 16, 24, 32, for 1, 4 and 8 beams, and with data read from `.mat` and `.npz` files |
