#!/usr/bin/env python3
"""
gen_lms_data.py - make RF test data for lms_test.c (Block-LMS on the accelerator)

Scenario: system identification of an unknown multipath channel.
    x[n]  = transmitted RF baseband signal (BPSK, 16-QAM I-branch, tones or noise)
    d[n]  = h * x[n] + noise          (what the receiver sees)
    The LMS filter w must learn h.

Output: lms_data.h (Q15 int16 arrays + sizes) for the Vitis application, and
the expected result of the bit-exact fixed-point model (same maths as the
hardware) so you can compare with what the board prints.

Examples
    python gen_lms_data.py                                   # P=8, L=64
    python gen_lms_data.py --taps 8  --block 256 --blocks 60 # long blocks (split in 2 x 128)
    python gen_lms_data.py --taps 16 --block 64  --signal qam16 --snr 25 --plot
    python gen_lms_data.py --from-file my_rf.npz             # use your own x (and h)

--from-file: a .npz (numpy) or .csv file. npz keys: x (required), h (optional),
d (optional). csv: one column x, or two columns x,d. Values in floating point,
roughly within +-0.5 (they are scaled if larger).
"""
import argparse
import math
import numpy as np

BRAM_ROWS = 512      # rows of 8 int16 values per BRAM (Matrix A / B / C)
DIM_MAX = 248        # largest legal M/N/K (multiple of 8, <= 255)


# --------------------------------------------------------------- helpers
def q15(v):
    """float -> int16 Q15 with saturation"""
    return np.clip(np.round(np.asarray(v) * 32768.0), -32768, 32767).astype(np.int64)


def hw_round(acc):
    """exactly what write_back does in Q15 mode: sat16((acc + 2^14) >>> 15)"""
    return np.clip((acc + 16384) >> 15, -32768, 32767)


def choose_sub(P, L):
    """largest sub-block length Ls (multiple of 8, divides L) that fits the hardware"""
    for Ls in range(min(L, DIM_MAX) // 8 * 8, 7, -8):
        if L % Ls:
            continue
        S = L // Ls
        rows_a = (P + 8) * Ls // 8 + P * (2 + S) * P // 8
        rows_b = P + 8 + Ls + (2 + S) * P
        if (P + 8) <= DIM_MAX and (2 + S) * P <= DIM_MAX and rows_a <= BRAM_ROWS \
                and rows_b <= BRAM_ROWS and Ls <= 256:
            return Ls
    return None


def make_signal(kind, n, rng):
    if kind == "bpsk" or kind == "qam16":
        sps = 4                                              # samples per symbol
        nsym = n // sps + 16
        if kind == "bpsk":
            sym = rng.choice([-1.0, 1.0], nsym)
        else:                                                # I-branch of 16-QAM
            sym = rng.choice([-3.0, -1.0, 1.0, 3.0], nsym)
        up = np.zeros(nsym * sps)
        up[::sps] = sym
        t = np.arange(-2 * sps, 2 * sps + 1) / sps           # raised-cosine pulse
        beta = 0.35
        with np.errstate(divide="ignore", invalid="ignore"):
            p = np.sinc(t) * np.cos(math.pi * beta * t) / (1 - (2 * beta * t) ** 2)
        p[~np.isfinite(p)] = math.pi / 4 * np.sinc(1 / (2 * beta))
        x = np.convolve(up, p, mode="same")[:n]
    elif kind == "tones":
        k = np.arange(n)
        x = (np.cos(2 * math.pi * 0.05 * k) + 0.7 * np.cos(2 * math.pi * 0.13 * k + 1.0)
             + 0.5 * np.cos(2 * math.pi * 0.31 * k + 2.0)) + 0.05 * rng.standard_normal(n)
    else:                                                    # white noise
        x = rng.uniform(-1, 1, n)
    return 0.5 * x / np.max(np.abs(x))                       # peak 0.5 (headroom)


def make_channel(P, rng):
    """multipath: decaying taps with random signs, sum |h| = 0.9 (no overflow)"""
    h = rng.standard_normal(P) * np.exp(-np.arange(P) / (P / 3.0))
    h[0] = abs(h[0]) + 0.5
    return 0.9 * h / np.sum(np.abs(h))


# --------------------------------------------------------------- models
def lms_fixed(xq, dq, P, L, Ls, NB, muq):
    """bit-exact model of lms_test.c / the hardware. Returns w (int) and per-block MSE."""
    S = L // Ls
    w = np.zeros(P, dtype=np.int64)
    mse = []
    for b in range(NB):
        g_sum = np.zeros(P, dtype=np.int64)
        err = 0.0
        for s in range(S):
            n0 = P - 1 + b * L + s * Ls
            X = np.array([xq[n0 - k: n0 - k + Ls] for k in range(P)])   # P x Ls
            d = dq[n0: n0 + Ls]
            r = hw_round(X.T @ w - 32768 * d)                         # step 1: y - d
            g = hw_round(X @ r)                                       # step 2: X r
            g_sum += g
            err += float(np.sum((r / 32768.0) ** 2))
        w = hw_round(32768 * w - muq * g_sum)                         # step 3
        mse.append(err / L)
    return w, np.array(mse)


def lms_float(x, d, P, L, NB, mu):
    w = np.zeros(P)
    mse = []
    for b in range(NB):
        n0 = P - 1 + b * L
        X = np.array([x[n0 - k: n0 - k + L] for k in range(P)])
        e = d[n0: n0 + L] - X.T @ w
        w = w + mu * (X @ e)
        mse.append(float(np.mean(e ** 2)))
    return w, np.array(mse)


# --------------------------------------------------------------- output
def c_array(name, vals, per_line=12):
    lines = []
    for i in range(0, len(vals), per_line):
        lines.append("    " + ", ".join(f"{int(v):6d}" for v in vals[i:i + per_line]))
    return f"static const int16_t {name}[{len(vals)}] = {{\n" + ",\n".join(lines) + "\n};\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--taps", "-P", type=int, default=8, help="filter length P (multiple of 8)")
    ap.add_argument("--block", "-L", type=int, default=64, help="block length L (multiple of 8)")
    ap.add_argument("--blocks", "-B", type=int, default=100, help="number of blocks")
    ap.add_argument("--signal", choices=["bpsk", "qam16", "tones", "noise"], default="bpsk")
    ap.add_argument("--snr", type=float, default=30.0, help="SNR of d in dB")
    ap.add_argument("--mu", type=float, default=None, help="step size (default: auto)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--from-file", default=None, help=".npz or .csv with your own x (and h / d)")
    ap.add_argument("--out", default="lms_data.h")
    ap.add_argument("--plot", action="store_true", help="plot MSE curves (needs matplotlib)")
    a = ap.parse_args()

    P, L, NB = a.taps, a.block, a.blocks
    if P % 8 or L % 8 or P < 8 or L < 8:
        raise SystemExit("taps and block must be multiples of 8")
    Ls = choose_sub(P, L)
    if Ls is None:
        raise SystemExit(f"P={P}, L={L} does not fit in the BRAMs; use fewer taps")
    rng = np.random.default_rng(a.seed)
    n = P - 1 + NB * L

    h = None
    if a.from_file:
        if a.from_file.endswith(".npz"):
            f = np.load(a.from_file)
            x = np.asarray(f["x"], float)
            h = np.asarray(f["h"], float) if "h" in f else None
            d_in = np.asarray(f["d"], float) if "d" in f else None
        else:
            m = np.loadtxt(a.from_file, delimiter=",", ndmin=2)
            x, d_in = m[:, 0], (m[:, 1] if m.shape[1] > 1 else None)
        if len(x) < n:
            NB = (len(x) - (P - 1)) // L
            n = P - 1 + NB * L
            print(f"note: file is short, using {NB} blocks")
        x = x[:n]
        scale = 0.5 / max(np.max(np.abs(x)), 1e-12)
        x = x * scale
        if d_in is not None:
            d = d_in[:n] * scale
        else:
            if h is None:
                h = make_channel(P, rng)
            h = np.resize(h, P) if len(h) != P else h
            d = np.convolve(x, h)[:n]
    else:
        x = make_signal(a.signal, n, rng)
        h = make_channel(P, rng)
        d = np.convolve(x, h)[:n]
    if a.snr < 200 and (h is not None or not a.from_file):
        p_sig = np.mean(d ** 2)
        d = d + rng.standard_normal(n) * math.sqrt(p_sig / 10 ** (a.snr / 10))
    if np.max(np.abs(d)) > 0.95:
        d *= 0.95 / np.max(np.abs(d))

    var_x = float(np.mean(x ** 2))
    mu = a.mu if a.mu is not None else 2.0 / (L * P * var_x)
    muq = int(round(mu * 32768))
    if not 1 <= muq <= 32767:
        raise SystemExit(f"mu={mu:g} is outside the Q15 range; choose another --mu")
    mu = muq / 32768.0

    xq, dq = q15(x), q15(d)
    w_fix, mse_fix = lms_fixed(xq, dq, P, L, Ls, NB, muq)
    w_flt, mse_flt = lms_float(xq / 32768.0, dq / 32768.0, P, L, NB, mu)
    hq = q15(h) if h is not None else np.zeros(P, dtype=np.int64)

    with open(a.out, "w", encoding="ascii") as f:
        f.write("/* generated by gen_lms_data.py - do not edit */\n")
        f.write(f"/* signal={a.signal if not a.from_file else a.from_file}, SNR={a.snr} dB, "
                f"seed={a.seed}, mu={mu:.6f} */\n")
        f.write("#ifndef LMS_DATA_H\n#define LMS_DATA_H\n#include <stdint.h>\n\n")
        f.write(f"#define LMS_P       {P}      /* filter taps                     */\n")
        f.write(f"#define LMS_L       {L}      /* block length (samples / update) */\n")
        f.write(f"#define LMS_SUB     {Ls}      /* hardware sub-block length       */\n")
        f.write(f"#define LMS_BLOCKS  {NB}\n")
        f.write(f"#define LMS_MU_Q15  {muq}      /* step size mu in Q15             */\n")
        f.write(f"#define LMS_NSAMP   {n}\n")
        f.write(f"#define LMS_HAVE_H  {1 if h is not None else 0}\n\n")
        f.write(c_array("lms_x", xq))
        f.write(c_array("lms_d", dq))
        f.write(c_array("lms_h", hq))
        f.write("/* expected final weights from the bit-exact model */\n")
        f.write(c_array("lms_w_expect", w_fix))
        f.write("\n#endif\n")

    print(f"wrote {a.out}: P={P} L={L} (sub-block {Ls} x {L // Ls}) blocks={NB} "
          f"samples={n} mu={mu:.6f} (Q15 {muq})")
    print(f"MSE first block {10 * np.log10(mse_fix[0] + 1e-12):6.1f} dB, "
          f"last block {10 * np.log10(mse_fix[-1] + 1e-12):6.1f} dB (fixed-point model)")
    print("tap   true h    fixed-point w   float w")
    for k in range(P):
        hv = h[k] if h is not None else float("nan")
        print(f"{k:3d}  {hv:8.4f}   {w_fix[k] / 32768:8.4f}       {w_flt[k]:8.4f}")

    if a.plot:
        import matplotlib.pyplot as plt
        plt.plot(10 * np.log10(mse_fix + 1e-12), label="fixed-point (= hardware)")
        plt.plot(10 * np.log10(mse_flt + 1e-12), "--", label="floating point")
        plt.xlabel("block")
        plt.ylabel("MSE (dB)")
        plt.title(f"Block LMS, P={P}, L={L}, {a.signal}")
        plt.grid(True)
        plt.legend()
        plt.show()


if __name__ == "__main__":
    main()
