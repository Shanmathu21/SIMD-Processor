#!/usr/bin/env python3
"""
plot_bf.py - plots for the beamforming demo (bf_prog.c on the Zybo)

Reads bf_ref.npz (written by gen_bf_data.py: scene, data, model results) and,
if given, the board's UART output (the lines that start with '@'), then shows
    1. learning curve: error power per beam, board vs bit-exact model vs
       floating point vs the Wiener (MMSE) limit
    2. beam patterns: gain of every beam over the angle, users and jammers marked
    3. beam outputs: the received signal at one antenna vs the beam outputs
       (QPSK points appear only after beamforming)
and prints whether the board's weights are bit-exact with the model.

Examples
    python plot_bf.py                              # model only (before the board)
    python plot_bf.py --log board.txt              # with a saved UART log
    python plot_bf.py --port COM5                  # read the UART live (pyserial),
                                                   # saves board.txt, then plots
    python plot_bf.py --log board.txt --save fig   # also writes fig_*.png for the report
"""
import argparse
import math
import sys
import numpy as np

ANT = 8


def db(v):
    return 10.0 * np.log10(np.maximum(np.asarray(v, dtype=float), 1e-30))


def steer(deg):
    return np.exp(1j * math.pi * np.arange(ANT) * math.sin(math.radians(deg)))


# --------------------------------------------------------------- board log
def parse_log(lines):
    """the '@' lines of bf_prog.c -> dict"""
    r = {"mse": {}, "w": {}, "t": {}, "check": {}, "bf": {}, "ended": False}
    for raw in lines:
        i = raw.find("@")
        if i < 0:
            continue
        p = raw[i:].strip().split(",")
        tag = p[0]
        try:
            if tag == "@MSE":
                r["mse"][int(p[1])] = [float(v) for v in p[2:]]
            elif tag == "@W":
                v = [int(x) for x in p[2:18]]
                r["w"][int(p[1])] = np.array([v[2 * m] + 1j * v[2 * m + 1] for m in range(ANT)])
            elif tag in ("@T", "@CHECK", "@BF"):
                key = {"@T": "t", "@CHECK": "check", "@BF": "bf"}[tag]
                for kv in p[1:]:
                    if "=" in kv:
                        k, v = kv.split("=", 1)
                        r[key][k] = v
            elif tag == "@END":
                r["ended"] = True
        except (ValueError, IndexError):
            print(f"note: could not read line: {raw.strip()}")
    return r


def read_serial(port, baud, out_path, timeout_s):
    import serial                                          # pip install pyserial
    lines = []
    print(f"reading {port} at {baud} baud - start the program on the board (Ctrl+C to stop)")
    with serial.Serial(port, baud, timeout=timeout_s) as s, open(out_path, "w", encoding="ascii",
                                                                errors="replace") as f:
        while True:
            b = s.readline()
            if not b:
                print("timeout: no more data")
                break
            line = b.decode("ascii", errors="replace").rstrip("\r\n")
            print(line)
            f.write(line + "\n")
            lines.append(line)
            if line.strip().startswith("@END"):
                break
    print(f"saved {out_path}")
    return lines


# --------------------------------------------------------------- plots
def show(npz_path, log, save=None, no_show=False):
    import matplotlib
    if no_show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    z = np.load(npz_path, allow_pickle=True)
    nb, lc, nblk = int(z["nb"]), int(z["lc"]), int(z["nblk"])
    x, d = z["x"], z["d"]
    src_deg, src_beam = z["src_deg"], z["src_beam"]
    have_scene = bool(z["have_scene"])
    w_model = z["w_fix"]                                   # 8 x nb complex
    w_int = z["w_fix_int"]                                 # 16 x 8 (rows Im, Re)

    # ---------------- board results
    w_hw, nmse_hw = None, None
    if log is not None:
        if len(log["w"]) == nb:
            w_hw = np.stack([log["w"][b] for b in range(nb)], axis=1) / 32768.0
            same = all(int(round(log["w"][b][m].real)) == int(w_int[8 + m, b]) and
                       int(round(log["w"][b][m].imag)) == int(w_int[m, b])
                       for b in range(nb) for m in range(ANT))
            print(f"board weights vs model: {'PASS (bit-exact)' if same else 'FAIL'}")
        else:
            print("board log has no (complete) @W lines - weights from the model are shown")
        if log["mse"]:
            nmse_hw = np.full((nblk, nb), np.nan)
            for k, v in log["mse"].items():
                if 0 <= k < nblk:
                    nmse_hw[k, :len(v)] = v[:nb]
        if log["check"]:
            print("board checks: " + ", ".join(f"{k} {v}" for k, v in log["check"].items()))
        if log["t"]:
            t = log["t"]
            arm, blk, stm = (float(t.get(k, 0)) for k in ("arm_us", "block_us", "stream_us"))
            print(f"board time per block: ARM {arm:.2f} us, program per block {blk:.2f} us, "
                  f"stream {stm:.2f} us" + (f" -> speed-up vs the ARM {arm / stm:.2f}x" if stm > 0 else ""))
            print(f"PL cycles per block: {t.get('block_cycles', '?')}")
    w_show = w_hw if w_hw is not None else w_model
    who = "board" if w_hw is not None else "model"

    colors = plt.rcParams["axes.prop_cycle"].by_key()["color"]
    col = lambda b: colors[b % len(colors)]
    figs = []

    # ---------------- 1. learning curve
    f1, ax = plt.subplots(figsize=(9, 5))
    blocks = np.arange(nblk)
    for b in range(nb):
        ax.plot(blocks, db(z["nmse_fix"][:, b]), color=col(b), lw=1.2, label=f"beam {b} model (fixed point)")
        ax.plot(blocks, db(z["nmse_flt"][:, b]), color=col(b), lw=0.8, ls="--", alpha=0.6)
        ax.axhline(db(z["nmse_opt"][b]), color=col(b), lw=0.8, ls=":", alpha=0.7)
        if nmse_hw is not None:
            ax.plot(blocks[::3], nmse_hw[::3, b], "o", ms=3, color=col(b), mfc="none")
    ax.plot([], [], "k--", lw=0.8, label="floating point")
    ax.plot([], [], "k:", lw=0.8, label="Wiener (best possible)")
    if nmse_hw is not None:
        ax.plot([], [], "ko", ms=3, mfc="none", label="board (every 3rd block)")
    ax.set_xlabel(f"block ({lc} snapshots each)")
    ax.set_ylabel("error power / pilot power (dB)")
    ax.set_title("Complex Block-LMS beamformer: learning curve")
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8, ncol=2)
    figs.append(("learning", f1))

    # ---------------- 2. beam patterns
    ang = np.linspace(-90, 90, 721)
    a_mat = np.array([steer(v) for v in ang])              # angles x 8
    f2, ax = plt.subplots(figsize=(9, 5))
    for b in range(nb):
        g = np.abs(a_mat @ w_show[:, b].conj()) ** 2
        own = [v for v, sb in zip(src_deg, src_beam) if sb == b]
        ref = np.abs(steer(own[0]) @ w_show[:, b].conj()) ** 2 if own else np.max(g)
        ax.plot(ang, db(g / ref), color=col(b), lw=1.3, label=f"beam {b}")
    for v, sb in zip(src_deg, src_beam):
        if sb >= 0:
            ax.axvline(v, color=col(int(sb)), lw=1, ls="--", alpha=0.8)
            ax.text(v, 5, f"user {int(sb)}", rotation=90, va="bottom", ha="right", fontsize=8, color=col(int(sb)))
        else:
            ax.axvline(v, color="k", lw=1.5, ls="-.")
            ax.text(v, 5, "jammer", rotation=90, va="bottom", ha="right", fontsize=8)
    ax.set_xlim(-90, 90)
    ax.set_ylim(-70, 15)
    ax.set_xlabel("angle (degrees)")
    ax.set_ylabel("gain relative to own user (dB)")
    ax.set_title(f"Beam patterns after {nblk} blocks ({who} weights)")
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8, loc="lower left")
    figs.append(("patterns", f2))

    # ---------------- 3. outputs: one antenna vs each beam (last 20 blocks)
    tail = slice(max(0, x.shape[1] - 20 * lc), x.shape[1])
    ncol = min(nb, 4) + 1
    nrow = int(math.ceil((nb + 1) / ncol))
    f3, axs = plt.subplots(nrow, ncol, figsize=(2.6 * ncol, 2.6 * nrow), squeeze=False)
    x0 = x[0, tail]
    axs[0][0].plot(x0.real, x0.imag, ".", ms=2, color="gray")
    axs[0][0].set_title("antenna 0 (input)", fontsize=9)
    for b in range(nb):
        y = w_show[:, b].conj() @ x[:, tail]
        ax = axs[(b + 1) // ncol][(b + 1) % ncol]
        ax.plot(y.real, y.imag, ".", ms=2, color=col(b))
        ax.plot(d[b, tail].real, d[b, tail].imag, "k+", ms=8)
        ax.set_title(f"beam {b} output", fontsize=9)
    for r in axs:
        for ax in r:
            ax.set_aspect("equal", "datalim")
            ax.tick_params(labelsize=7)
            ax.grid(True, alpha=0.3)
    for k in range(nb + 1, nrow * ncol):
        axs[k // ncol][k % ncol].axis("off")
    f3.suptitle(f"Last 20 blocks: QPSK users separated by the beams (+ = pilot), {who} weights", fontsize=10)
    f3.tight_layout()
    figs.append(("outputs", f3))

    # ---------------- summary
    if have_scene:
        pw, npow = z["src_pow"], float(z["noise_pow"])
        print("beam   SINR in   SINR out   nulls toward the other sources (dB)")
        for b in range(nb):
            h = np.array([w_show[:, b].conj() @ steer(v) for v in src_deg])
            p = pw * np.abs(h) ** 2
            own = p[src_beam == b].sum()
            rest = p[src_beam != b].sum() + npow * np.vdot(w_show[:, b], w_show[:, b]).real
            sin = pw[src_beam == b].sum() / (pw[src_beam != b].sum() + npow)
            g_own = np.abs(h[src_beam == b]) ** 2
            nulls = [f"{db(np.abs(h[s]) ** 2 / g_own[0]):.0f}" for s in range(len(src_deg)) if src_beam[s] != b]
            print(f"{b:4d}   {db(sin):6.1f}   {db(own / rest):7.1f}    {' '.join(nulls)}")

    if save:
        for name, f in figs:
            f.savefig(f"{save}_{name}.png", dpi=130, bbox_inches="tight")
        print("saved " + ", ".join(f"{save}_{n}.png" for n, _ in figs))
    if not no_show:
        plt.show()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--npz", default="bf_ref.npz", help="from gen_bf_data.py")
    ap.add_argument("--log", default=None, help="saved UART output of bf_prog.c")
    ap.add_argument("--port", default=None, help="read the UART live, e.g. COM5 or /dev/ttyUSB1")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--out", default="board.txt", help="where --port saves the log")
    ap.add_argument("--timeout", type=float, default=120.0, help="seconds without data before --port stops")
    ap.add_argument("--save", default=None, help="file name prefix for PNG files")
    ap.add_argument("--no-show", action="store_true", help="only save, do not open windows")
    a = ap.parse_args()

    log = None
    if a.port:
        log = parse_log(read_serial(a.port, a.baud, a.out, a.timeout))
    elif a.log:
        with open(a.log, encoding="ascii", errors="replace") as f:
            log = parse_log(f.readlines())
    if log is not None and not log["ended"]:
        print("note: the log has no @END line (program stopped early or the log is cut)")
    show(a.npz, log, save=a.save, no_show=a.no_show)


if __name__ == "__main__":
    sys.exit(main())
