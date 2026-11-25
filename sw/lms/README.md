# Block-LMS on the matrix accelerator

Adaptive FIR filter (Block LMS) where **every multiply-add runs in the accelerator**.
The ARM only arranges samples, starts DMA transfers and writes registers.

**v2:** data for Matrix A goes through DMA 0 (HP0) and data for Matrix B through
DMA 1 (HP2); results come back through DMA 0. The maths, the data file and the
Python model are unchanged from v1, so results are bit-identical.

| File | Purpose |
|---|---|
| `gen_lms_data.py` | Python: makes RF test data (or takes yours) → `lms_data.h`, plus a bit-exact model |
| `lms_data.h` | generated data: sizes, Q15 samples `x`, `d`, true channel `h`, expected weights |
| `lms_test.c` | Vitis program: runs LMS on the accelerator, checks it, prints MSE and timing |
| `lms_prog.c` | **v2.4**: the same LMS as one program per block (`MOV` keeps r, g, w inside the PL), compared with the v2 flow; needs the v2.4 bitstream and `../simd_drv.c/.h`, `../simd_isa.h` |
| `../mm_accel.h` | register map (shared with the other programs) |

## How LMS maps onto matrix multiplies

P = taps, L = block length, X = P×L tap-delay matrix (`X[k][j] = x[n_j − k]`).

| Step | Maths | Accelerator call |
|---|---|---|
| 1 | r = Xᵀw − d  (= y − d = −e) | MMUL with TA: A stored as `[X ; dᵀ ; 0]`, B = `[w ; −1]`. Q15 −1.0 = −32768 is exact |
| 2 | g = X r | MMUL, reuses the same X already in Matrix A BRAM |
| 3 | w ← w − μ g  (= w + μ X e) | MMUL `[½I  ½I  −μI] · [w ; w ; g]`; the two halves give an exact 1.0 |

Vectors are kept as P×8 / L×8 matrices (value in column 0). That is the same
layout the accelerator writes out, so each result goes
`Matrix C BRAM → DMA → DDR → DMA → Matrix B BRAM` without the ARM touching it.

Blocks longer than one hardware call (any dimension is at most 248) are split
into sub-blocks; their gradients are added inside step 3. For example
L = 256 runs as 2 × 128.

## Steps

1. **Make the data** (Python 3 with numpy; matplotlib only for `--plot`):
   ```
   python gen_lms_data.py --taps 8 --block 64 --blocks 100 --signal bpsk
   python gen_lms_data.py --taps 16 --block 256 --blocks 40 --signal noise
   python gen_lms_data.py --from-file my_rf.npz         # your own MATLAB/Python samples
   ```
   - `--signal`: `bpsk`, `qam16` (I-branch, raised-cosine pulses), `tones`, `noise`
   - `--snr` dB, `--mu` step size (default chosen automatically), `--plot` for the MSE curve
   - Your own data: `.npz` with key `x` (and optionally `h` or `d`), or a `.csv` with
     column x (or x,d). From MATLAB: `writematrix([x d], 'my_rf.csv')`.
   - P and L must be multiples of 8. The script picks the sub-block length and refuses
     sizes that do not fit in the BRAMs.
2. **Vitis:** create a new application on a platform made from the **v2**
   `mm_system.xsa` (the v1 platform has only one DMA).
   In its `src/` put only **`lms_test.c`, `lms_data.h` and `mm_accel.h`**, with no other
   file that has a `main()`. Build.
3. Serial terminal 115200 baud on the board's *USB Serial Port*, then
   **Run As → Launch on Hardware**.

After changing sizes or data, run the Python script again, copy the new
`lms_data.h` into `src/`, rebuild and run.

## Output (example, P=8, L=64)
```
===== Block-LMS on the matrix accelerator =====
taps P=8, block L=64 (1 hardware sub-block(s) of 64), 100 blocks, mu=0.041412
block   MSE (dB)   hw == ref
    0      -24.2   yes
  ...
   99      -44.2   yes
tap   learned w (hw)   reference   expected (Python)   true channel h
...
hardware vs ARM reference : PASS (0 of 100 blocks differ)
hardware vs Python model  : PASS (bit-exact)
```

## Tested on the board (original Zybo)
| Run | Accelerator calls | Result |
|---|---|---|
| P=8, L=64, 100 blocks, BPSK | 300 | final w bit-exact with ARM and Python |
| P=16, L=256 (2 × 128), 40 blocks, noise | 200 | bit-exact; w matches the true channel (max error 0.01) |

## Notes
- **Saturation.** In the first few blocks, g = X r can exceed ±1 and is clipped
  (the "saturated" count). LMS still converges; the Python model clips the same way.
- **Band-limited signals** (bpsk, qam16) make the error converge, but the taps need not
  equal `h`, because several filters give the same output. Use `--signal noise` to see w → h.
- **Speed.** For small P the ARM alone is faster: each block needs 2S+1 multiplies and
  5S+4 DMA transfers, and transfer setup dominates. The program prints both times. The
  hardware gains from larger P·L, from running several filters in the 8 columns, and from
  the planned instruction sequencer that keeps results inside the PL.
