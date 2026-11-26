# Adaptive beamforming on the accelerator

An 8-antenna array receives several users at once, plus jammers and noise.
For each user, a **beam** (8 complex weights) is learned with complex Block-LMS
from that user's known pilot. The beam then points at its user and puts
nulls on the other users and on the jammers. **Up to 8 beams are learned at the
same time**, one per column of the 8×8 PE array, so every multiply uses all 64 PEs.

The beamformer needs no new hardware: it runs on the **v2.8 bitstream**
(`hw/mm_system_v28.xsa`) as a program of 5 `MMUL`s, 5 `MOV`s and one `VSUB` per
block. The whole stream is **one RUN**: `LOOP` over the blocks, `WAIT` for each
block's DMA, ping/pong halves (`PP`), and `SIGNAL` when a half is free. The ARM
only starts the DMAs.

| File | Purpose |
|---|---|
| `gen_bf_data.py` | Python: makes the antenna data (or reads yours from MATLAB / an SDR) → `bf_data.h`, `bf_ref.npz`, plus a bit-exact model of the hardware |
| `bf_data.h` | generated: sizes, step size, the blocks as the DMA sends them, scene (angles, powers, steering vectors), expected final weights |
| `bf_prog.c` | Vitis program: ARM reference, (a) one program per block (checked every block, learning curve), (b) stream from one RUN; prints checks, weights, a beam/null/SINR table, times, and `@` lines for the plot |
| `plot_bf.py` | PC: learning curve, beam patterns, beam outputs (QPSK constellations); reads a saved UART log or the serial port |
| `bf_ref.npz` | generated: data and model results for `plot_bf.py` (must come from the same run as `bf_data.h`) |
| `../host/` | the accelerator as a C model on a PC: runs `bf_prog.c` without the board (see `../host/README.md`) |

## The maths, mapped onto the accelerator

Beam b has 8 complex weights **w**; its output is y = **w**ᴴ**x**, its error is
e = d − y (d = pilot of user b), and complex LMS updates **w** += μ Σ **x** e\*
once per block of LC snapshots. In real numbers (r = Re, i = Im):

    Re y = xr·wr + xi·wi              Re Δw = μ Σ (xr er + xi ei)
    Im y = xi·wr − xr·wi              Im Δw = μ Σ (xi er − xr ei)

All beams together form one 16 × 8 real matrix W = [Im w; Re w] (16 rows =
8 antennas × I/Q, 8 columns = 8 beams).

**One block** = 32 rows of LC values, sent by one DMA into Matrix A:

| Rows | Content |
|---|---|
| 0–7 | Re d of beams 0–7 (0 for unused beams) |
| 8–15 | Im x of antennas 0–7 |
| 16–23 | Re x of antennas 0–7 |
| 24–31 | Im d of beams 0–7 |

Matrix B holds `−I | Im w | Re w | −Im w | −I` (40 rows). Choosing the K range
of each multiply picks the right rows, so the complex product needs no extra copies:

| Step | Instruction | Computes | Size (M×N×K) |
|---|---|---|---|
| 1 | `MMUL Q15 TA` A rows 0–23 × B rows 0–23 | R_re = [Re d; Im x; Re x]ᵀ [−I; Im w; Re w] = Re y − Re d | LC×8×24 |
| 2 | `MMUL Q15 TA` A rows 8–31 × B rows 16–39 | R_im = [Im x; Re x; Im d]ᵀ [Re w; −Im w; −I] = Im y − Im d | LC×8×24 |
| 3 | `MOV` C → B | R next to the update operand | 2·LC rows |
| 4 | `MMUL Q15` × 2 | G1 = [Im x; Re x] R_re, G2 = [Im x; Re x] R_im | 16×8×LC each |
| 5 | `MOV` C → B | G1, G2 | 32 rows |
| 6 | `MMUL Q15` | W = [½I ½I −μI μP] [W; W; G1; G2] (P swaps and negates halves) | 16×8×64 |
| 7 | `MOV` ×3, `VSUB` | new W into the three places it is read from; −Im w = 0 − Im w (vector lanes) | 16 / 8 rows |

R = y − d = −e, so subtracting μG is the LMS step. −1.0 = −32768 is exact in
Q15, and the two halves ½I + ½I give an exact 1.0, as in the LMS program.

**BRAM map**: Matrix A has the block ping at row 0, pong at row 256, the update
constants at 128 and 8 zero rows at 384. Matrix B has `−I | W | −Im w | −I` at
0, R at 40, and [W; W; G1; G2] at 40 + 2·LC. Matrix C has R at 0, G at 256 and
the new W at 384. LC can be 8 to 32 snapshots (the block must fit in half of
Matrix A next to the constants).

**Stream program** (printed by `bf_prog.c`, LC = 32, 150 blocks):

```
   0  LOOP   150 times, body to 17, ping/pong A
   1  WAIT   event 6 (DMA into A), timeout 12207 x 1024 clocks
   2  CFG    M=32 N=8 K=24
   3  MMUL   C[0] = A[0] * B[0] Q15 TA PP
   4  MMUL   C[32] = A[32] * B[16] Q15 TA PP
   5  MOV    B[40] <- C[0], 64 rows
   6  CFG    M=16 N=8 K=32
   7  MMUL   C[256] = A[32] * B[40] Q15 PP
   8  MMUL   C[272] = A[32] * B[72] Q15 PP
   9  SIGNAL 0
  10  MOV    B[136] <- C[256], 32 rows
  11  CFG    M=16 N=8 K=64
  12  MMUL   C[384] = A[128] * B[104] Q15
  13  MOV    B[8] <- C[384], 16 rows
  14  CFG    M=8 N=8 K=8
  15  VSUB   B[24] = A[384] - C[384]
  16  MOV    B[104] <- C[384], 16 rows
  17  MOV    B[120] <- C[384], 16 rows
  18  END
```

## Steps

1. **Make the data** (Python 3 with numpy; matplotlib for the plots, scipy only for `.mat` files):
   ```
   python gen_bf_data.py                       # 4 users (-45, -15, 10, 40 deg), jammer at 25 deg
   python gen_bf_data.py --plot                # also show the model's plots
   python gen_bf_data.py --users=-60,-42,-25,-8,8,25,42,60 --jammers=   # 8 beams
   python gen_bf_data.py --jammers=25,-70 --jsr 15 --snr 15
   ```
   Options: `--users` / `--jammers` (degrees; lists that start with a minus sign need `=`),
   `--snr` (per user and antenna, dB), `--jsr` (jammer power above one user, dB),
   `--block` (snapshots per block, 8–32), `--blocks` (≤ 255, one `LOOP`), `--mu`, `--seed`.
   The script prints the model's final error, the output SINR, and the Wiener (best possible) values.
2. **Optional, on the PC:** run `bf_prog.c` on the C model of the accelerator
   (see `../host/README.md`). It gives the same checks and `@` lines as the
   board, but not the board's timing.
3. **Vitis 2020.1:** platform from **`hw/mm_system_v28.xsa`** (the bitstream that
   passed the v2.8 board tests), empty application, in `src/` only
   **`bf_prog.c`, `bf_data.h`, `../simd_drv.c`, `../simd_drv.h`, `../simd_isa.h`,
   `../mm_accel.h`** (no other `main()`). Build with **-O2**. Serial terminal
   115200 baud, **Run As → Launch on Hardware**.
4. **Save the UART output** to a file (terminal logging, e.g. `board.txt`), or let
   the plot script read the port: `python plot_bf.py --port COM5` (it stops at `@END`).
5. **Plots:** `python plot_bf.py --log board.txt --save fig` writes
   `fig_learning.png`, `fig_patterns.png` and `fig_outputs.png`, and prints whether
   the board's weights are bit-exact with the model.

After changing the scene, run `gen_bf_data.py` again and copy the new
`bf_data.h` into `src/`. Keep `bf_ref.npz` from the same run for the plots.

## Board results (original Zybo, v2.8 bitstream, -O2)

Run on 2026-11-26 with `hw/mm_system_v28.xsa` (the same bitstream as the v2.8
board tests). The UART logs are in [`results/`](results/); the figures
`results/fig_*.png` come from the default case.

**All 7 cases pass every check on the board**: ARM vs Python bit-exact, (a) 0 of
150 blocks differ from the ARM, (b) 150 SIGNALs and final W equal to the ARM, final
weights bit-exact with the Python model (also confirmed by `plot_bf.py --log`).
Each case is 150 blocks.

| Case (log) | Beams | LC | ARM only | (a) program per block | (b) stream, one RUN | Stream vs ARM | PL cycles / block | SINR out (dB) |
|---|---|---|---|---|---|---|---|---|
| default, 4 users + jammer (`board_b4_lc32.txt`) | 4 | 32 | 72.24 µs | 25.46 µs | **6.89 µs** | **10.5×** | 850 | 28.4 – 28.7 |
| 4 users + jammer (`board_b4_lc24.txt`) | 4 | 24 | 59.04 µs | 22.65 µs | 6.12 µs | 9.6× | 754 | 28.5 – 28.7 |
| 4 users + jammer (`board_b4_lc16.txt`) | 4 | 16 | 37.75 µs | 19.87 µs | 5.34 µs | 7.1× | 658 | 28.5 – 28.6 |
| 4 users + jammer (`board_b4_lc8.txt`) | 4 | 8 | 22.42 µs | 17.52 µs | 4.57 µs | 4.9× | 562 | 28.2 – 28.5 |
| 1 user + jammer (`board_b1_lc32.txt`) | 1 | 32 | 19.89 µs | 25.27 µs | 6.89 µs | 2.9× | 850 | 29.0 |
| **8 users, no jammer** (`board_b8_nojam.txt`) | 8 | 32 | 140.78 µs | 25.54 µs | **6.89 µs** | **20.4×** | 850 | **28.3 – 28.8** |
| 8 users + jammer (`board_b8_lc32.txt`) | 8 | 32 | 140.81 µs | 25.56 µs | 6.89 µs | 20.4× | 850 | 1.4 – 24.4 (see below) |

- **The PL time does not depend on the number of beams** (850 cycles for 1, 4 or 8
  beams at LC = 32), while the ARM's time grows with it. That is why the speed-up
  goes from 2.9× (1 beam) to 20.4× (8 beams, all 64 PEs used).
- **PL cycles grow by 12 per snapshot** (562 at LC = 8 to 850 at LC = 32). The
  stream takes the PL time plus about 0.09 µs per block, so the ARM and the DMA are
  fully hidden. The C model estimated 816 cycles at LC = 32; the board needs 850 (+4%).
- **8 users + 1 jammer** = 9 sources, but 8 antennas can null at most 7. The
  board is still bit-exact; the low SINR of beams 4–7 comes from the scene (users at
  60° and 75° are 15° apart, so beams 6 and 7 cannot separate them), not from the
  hardware. With 8 users and no jammer every beam reaches 28.3–28.8 dB.

Default case, as printed by the board (the same numbers as the C model):

```
ARM reference vs Python model: PASS (bit-exact)
(a) per block vs ARM: PASS (0 of 150 blocks differ)
(b) stream: 150 SIGNALs, final W vs ARM: PASS
final weights (stream) vs Python model: PASS (bit-exact)

Response of each beam toward each source (dB, relative to its own user)
beam  user0   -45  user1   -15  user2   +10  user3   +40  jammer   +25   SINR in -> out (dB)
   0           0.0         -58.9         -66.6         -66.2         -52.1    -11.1 ->  28.4
   1         -54.3           0.0         -65.2         -61.7         -51.4    -11.1 ->  28.4
   2         -63.2         -63.1           0.0         -52.7         -57.4    -11.1 ->  28.7
   3         -55.9         -68.0         -63.5           0.0         -52.7    -11.1 ->  28.5
```

Each beam keeps its own user at 0 dB and puts 51–68 dB nulls on the other three
users and the jammer. The SINR of a user rises from −11 dB (one antenna, jammer
10 dB above each user) to +28.5 dB, within 0.2 dB of the Wiener solution. The
error power falls by about 28 dB in about 70 blocks (`fig_learning.png`).

```
per block (32 snapshots, 4 beam(s))   time      vs ARM   interrupts   PL cycles
ARM only                             72.24 us   1.00x
(a) program per block, r/w read      25.46 us    2.84x      4.0          850
(b) stream, one RUN                   6.89 us   10.48x      2.0          854 (incl. WAIT)
PL compute per block: 850 cycles = 6.80 us at 125 MHz (from (a))
```

The timing table compares three things per block: the ARM alone, (a) one
program per block (load, run, read r and w back), and (b) the stream.

## Your own data (MATLAB, SDR)

`gen_bf_data.py --from-file capture.mat` (or `.npz`) takes
- `X`: 8 × N complex, antenna samples (row m = antenna m; any scale, it is normalized)
- `D`: B × N complex, the pilot of each beam (B ≤ 8)
- optional `user_deg` (B angles) and `jam_deg`: used to mark the plots and to
  print the beam/null table on the board (SINR needs the source powers, so
  it is printed only for generated scenes)

From MATLAB: `save('capture.mat', 'X', 'D', 'user_deg', 'jam_deg', '-v7')`.

## Notes
- **Fixed point.** Samples are scaled to a peak of 0.5 and the pilots so that
  the best weights stay below about 0.5 (no saturation in normal operation). The
  step size defaults to μ = 1 / (LC · trace R): stable for Block-LMS and
  converging in about 70 blocks. The bit-exact model and the floating-point LMS
  give the same learning curve (within 0.1 dB).
- **Unused beams** (fewer than 8 users) have zero pilots and stay at zero
  weights; they cost no extra time, but their PE column does no useful work.
- **Limits:** 8 antennas (I and Q make the 16 rows of W), up to 8 beams, LC = 8–32
  snapshots per block, up to 255 blocks per stream (one `LOOP`).
- **Checks on the board:** the ARM reference is compared with the Python model at
  start. Flow (a) compares r and w with the ARM after every block and prints the
  first difference (block, snapshot or row, beam). Flow (b) compares the final
  weights with both.
- **Verification before the board:** `tb/tb_mm_prog_system.sv` test 20 runs this
  stream program (8 beams, 3 blocks of 16 snapshots, random weights) in RTL
  simulation, bit-exact against the same maths in the testbench: **PASS**
  (Vivado 2020.1 xsim, 1991 cycles; the whole testbench passes 14,713 checks).
