# Beamforming demo: steps

One PowerShell command makes the data, builds the program, runs it on the Zybo,
checks it bit-exact against Python and draws the plots. No Vitis IDE needed.

## Before the demo (once, about 10 minutes)

1. **PC needs:** Vivado / Vitis 2020.1 at `D:\Xilinx\Downloads\2020.1` (only gcc,
   xsct and hw_server are used), Python 3 with `numpy` and `matplotlib`:
   ```powershell
   python -m pip install numpy matplotlib
   ```
2. **Board:** Zybo powered, USB cable in the **PROG/UART** port, jumper **JP5 on JTAG**.
3. **COM port:** Device Manager → Ports → "USB Serial Port (COMxx)". On our laptop it is
   **COM26**. If it is different, add `-Port COMxx` to every command below.
4. **Dry run:** do steps 1–3 below once, so you know it works on this PC.

## During the demo

### Step 1: open PowerShell or Command Prompt in the demo folder
```
cd C:\Users\<you>\Desktop\SIMD-Processor-2.8-final\SIMD-Processor-2.8-final\demo
```
All commands below use **`.\run_demo.bat`**: it works the same in Command Prompt and in PowerShell. You can also just
**double-click `run_demo.bat`** in File Explorer (runs scene A).

Do **not** type `.\run_demo.ps1` in Command Prompt: it only opens Notepad.
(PowerShell needs the `.\` in front; without it you get "run_demo is not recognized".)

### Step 2: scene A, the main demo (4 users + 1 jammer)
```
.\run_demo.bat
```
About 1 minute. The screen shows STEP 1 to STEP 5, then 3 plot windows open.

### Step 3: scene B, all 64 PEs (8 users, 20x faster)
```
.\run_demo.bat -Scene B
```

### Optional
```
.\run_demo.bat -Scene C                 # 2 stronger jammers, more noise
.\run_demo.bat -FromFile capture.mat    # your own MATLAB / SDR data (X: 8xN, D: BxN)
.\run_demo.bat -Scene B -SkipBoard      # model only, no board (backup if the board fails)
```
Results stay in `demo\out\sceneA\` (B, C, file): `board.txt` (UART output) and
`fig_learning.png`, `fig_patterns.png`, `fig_outputs.png`. You can open them again later.

## What to say at each step

**Intro (before running):** "8 antennas receive several users on the same frequency at
the same time, plus a strong jammer and noise. On one antenna everything is mixed. Our
accelerator learns one beam per user (8 complex weights). Each beam points at its user and
puts nulls on everyone else. All beams are learned at the same time, one per column of our
8×8 PE array."

| Screen | What to say |
|---|---|
| **STEP 1** data | Python makes the antenna signals. `input SINR -11.1 dB`: on one antenna, the user is 11 dB *below* the interference. `fixed` vs `Wiener`: our fixed-point maths reaches the best possible result within 0.2 dB. |
| **STEP 2** build | Our C program is compiled for the ARM with gcc -O2. |
| **STEP 3** board | The bitstream goes into the FPGA, the ARM and DDR are set up, the program starts. |
| `HWCFG 0x007d0208` | The software checks it talks to our v2.8 hardware (125 MHz, version 2.8). |
| `ARM reference vs Python model: PASS` | The ARM's own C version gives exactly the Python numbers, so it is a trustworthy reference. |
| Program listing | This is the program OUR hardware runs: matrix multiplies (`MMUL`), on-chip copies (`MOV`), a vector subtract (`VSUB`). |
| Table `error power ... hw == ARM` | The beams learn block by block: the error falls from 0 to about −28 dB. `yes` on every row: the hardware equals the ARM bit for bit in all 150 blocks. |
| `(b) stream program ... ONE RUN` | Now the hardware runs all 150 blocks by itself: `LOOP`, `WAIT` for the DMA, compute, `SIGNAL` the ARM. The ARM only feeds data. |
| `final weights ... PASS (bit-exact)` | The final beams are exactly the Python result. |
| Beam / null table | Each beam: its own user at 0 dB, every other user and the jammer at −51 to −68 dB (100,000 to 1,000,000 times weaker). SINR −11 dB → **+28.5 dB**. |
| Timing table | ARM alone 72 µs per block, our hardware **6.89 µs: 10.5× faster**. Scene B (8 beams): **20.4×**, because the hardware time stays the same while the ARM gets slower. |
| **STEP 5** | `board weights vs model: PASS (bit-exact)`: an independent check on the PC. |

**The plots:**
- `fig_patterns`: "Each colour is one beam. Its peak sits on its own user (dashed line),
  deep dips on the other users and on the jammer (black line)."
- `fig_outputs`: "Left: one antenna, a shapeless cloud. Right: each beam output, 4 clean
  points = the user's QPSK symbols, recovered."
- `fig_learning`: "The error drops about 28 dB in about 70 blocks; the board's dots lie
  exactly on the model's curve."

**Questions you may get:**
- *Why does 1 beam give only 2.9× but 8 beams 20×?* The hardware needs 850 cycles per block
  for 1 to 8 beams; only the ARM slows down with more beams.
- *8 users plus a jammer?* 9 sources, but 8 antennas can null at most 7: that is physics, and
  the board is still bit-exact.
- *Is the ARM comparison fair?* It is plain C with -O2, without the ARM's NEON vector unit;
  NEON code would make the ARM faster. The hardware times do not change.

## If something goes wrong

| Message | Fix |
|---|---|
| `No complete output from the board` | USB cable, board power, JP5 on JTAG, correct `-Port COMxx`; press the board's PS-SRST button and run again |
| `Access to the port 'COM26' is denied` | close any serial terminal (PuTTY, Tera Term, Vitis terminal) that has the port open |
| xsct error `no targets found` | unplug / replug USB, wait 5 s, run again |
| `python` not found / module missing | install Python 3, then `python -m pip install numpy matplotlib` |
| Board does not work at all | `.\run_demo.bat -SkipBoard` still shows the model plots; show the saved results in `sw\bf\results\` |
