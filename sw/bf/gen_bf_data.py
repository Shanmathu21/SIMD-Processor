#!/usr/bin/env python3
"""
gen_bf_data.py - antenna-array test data for bf_prog.c (adaptive beamforming
                 on the accelerator) and the bit-exact model of the hardware

Scene: a uniform linear array of 8 antennas, half a wavelength apart, receives
    users   : QPSK, each user sends a known pilot (training) sequence
    jammers : strong noise-like interferers without a pilot
    noise   : white, the same power on every antenna
Beam b learns 8 complex weights w_b with complex Block-LMS so that its output
y_b = w_b^H x follows the pilot of user b: the beam points at user b and puts
nulls on the other users and on the jammers. Up to 8 beams (one per column of
the 8x8 PE array) are learned at the same time.

Output
    bf_data.h   Q15 data in the BRAM layout of one block (what the DMA sends),
                sizes, step size, scene, expected final weights (bit-exact)
    bf_ref.npz  everything plot_bf.py needs: scene, data, model curves, weights

Examples
    python gen_bf_data.py                                       # 4 users, 1 jammer
    python gen_bf_data.py --plot                                # + model plots
    python gen_bf_data.py --users=-60,-40,-20,0,20,40,60,75 --jammers=   # 8 beams
    python gen_bf_data.py --jammers=25,-70 --jsr 15 --snr 15
    python gen_bf_data.py --from-file capture.mat               # MATLAB / SDR data
Lists that start with a minus sign need "=": --users=-45,-15,10,40

--from-file: .mat (MATLAB, saved with -v7) or .npz with
    X  8 x N complex   antenna samples (row m = antenna m)
    D  B x N complex   pilot / reference of beam b (B <= 8)
    optional: user_deg (B angles), jam_deg (angles), for the plots only
From MATLAB:  save('capture.mat', 'X', 'D', 'user_deg', 'jam_deg', '-v7')

Block layout (32 rows of LC values, row-major, = Matrix A rows when loaded):
    rows  0.. 7  Re d_b   pilot of beam b (0 for unused beams)
    rows  8..15  Im x_m   antenna m
    rows 16..23  Re x_m
    rows 24..31  Im d_b
"""
import argparse
import math
import os
import sys
import numpy as np

ANT = 8                  # antennas = PE rows; I and Q give 16 real inputs
BEAMS_MAX = 8            # beams = PE columns
ROWS_PER_BLOCK = 32      # Dr, Xi, Xr, Di (8 each)
LC_MAX = 32              # snapshots per block: ping/pong + constants fit in Matrix A
LOOP_MAX = 255           # LOOP count (8-bit)


# --------------------------------------------------------------- helpers
def q15(v):
    """float -> int16 Q15 with saturation (as int64 for the model)"""
    return np.clip(np.round(np.asarray(v) * 32768.0), -32768, 32767).astype(np.int64)


def rnd(acc):
    """write_back in Q15 mode: sat16((acc + 2^14) >>> 15)"""
    return np.clip((acc + 16384) >> 15, -32768, 32767)


def steer(deg, ant=ANT):
    """ULA steering vector, half-wavelength spacing: a_m = exp(j*pi*m*sin(theta))"""
    m = np.arange(ant)
    return np.exp(1j * math.pi * m * math.sin(math.radians(deg)))


def parse_list(s):
    s = (s or "").strip()
    return [float(v) for v in s.split(",") if v.strip() != ""]


def db(v):
    return 10.0 * np.log10(np.maximum(np.asarray(v, dtype=float), 1e-30))


# --------------------------------------------------------------- scene
def make_scene(users, jammers, snr_db, jsr_db, nsamp, rng):
    """complex baseband snapshots x (ANT x nsamp) and the pilots s (users x nsamp)"""
    nu = len(users)
    qpsk = np.array([1 + 1j, 1 - 1j, -1 + 1j, -1 - 1j]) / math.sqrt(2.0)
    s = qpsk[rng.integers(0, 4, (nu, nsamp))]                     # unit power
    x = np.zeros((ANT, nsamp), complex)
    src_pow, src_deg, src_beam = [], [], []
    for b, deg in enumerate(users):
        x += np.outer(steer(deg), s[b])
        src_pow.append(1.0); src_deg.append(deg); src_beam.append(b)
    ja = 10.0 ** (jsr_db / 20.0)                                   # jammer amplitude
    for deg in jammers:
        j = (rng.standard_normal(nsamp) + 1j * rng.standard_normal(nsamp)) / math.sqrt(2.0)
        x += np.outer(steer(deg), ja * j)
        src_pow.append(ja * ja); src_deg.append(deg); src_beam.append(-1)
    sigma = 10.0 ** (-snr_db / 20.0)                               # noise amplitude
    x += sigma * (rng.standard_normal((ANT, nsamp)) + 1j * rng.standard_normal((ANT, nsamp))) / math.sqrt(2.0)
    return x, s, np.array(src_deg), np.array(src_beam), np.array(src_pow), sigma * sigma


# --------------------------------------------------------------- block layout
def build_blocks(xq_re, xq_im, dq_re, dq_im, lc, nblk):
    """(nblk, 32, lc) int64: the exact values one DMA writes into Matrix A"""
    blk = np.zeros((nblk, ROWS_PER_BLOCK, lc), dtype=np.int64)
    nb = dq_re.shape[0]
    for k in range(nblk):
        c = slice(k * lc, (k + 1) * lc)
        blk[k, 0:nb] = dq_re[:, c]
        blk[k, 8:16] = xq_im[:, c]
        blk[k, 16:24] = xq_re[:, c]
        blk[k, 24:24 + nb] = dq_im[:, c]
    return blk


def make_a3(muq):
    """step-3 constants (16 x 64): W_new = A3 * [W; W; G1; G2], rows [Wi; Wr]"""
    a3 = np.zeros((16, 64), dtype=np.int64)
    for k in range(16):
        a3[k, k] = 16384                    # 1/2 W
        a3[k, 16 + k] = 16384               # 1/2 W  -> exactly 1.0 W
        a3[k, 32 + k] = -muq                # -mu * G1
        if k < 8:
            a3[k, 48 + k + 8] = muq         # Wi: -mu*(xi.rr - xr.ri) -> +mu * (xr.ri)
        else:
            a3[k, 48 + k - 8] = -muq        # Wr: -mu*(xr.rr + xi.ri) -> -mu * (xi.ri)
    return a3


# --------------------------------------------------------------- models
def model_fixed(blocks, muq, nb):
    """bit-exact model of the hardware program (and of the ARM reference).
    Returns W (16 x 8 int: rows Wi, Wr), per-block NMSE (nblk x nb), W history."""
    nblk, _, lc = blocks.shape
    w = np.zeros((16, 8), dtype=np.int64)
    wn = np.zeros((8, 8), dtype=np.int64)
    neg_i = -32768 * np.eye(8, dtype=np.int64)
    a3 = make_a3(muq)
    nmse = np.zeros((nblk, nb))
    hist = np.zeros((nblk, 16, 8), dtype=np.int64)
    for k in range(nblk):
        xa = blocks[k]
        bm = np.vstack([neg_i, w, wn, neg_i])              # Matrix B rows 0..39
        rt = rnd(xa[0:24].T @ bm[0:24])                    # y_re - d_re  (lc x 8)
        rb = rnd(xa[8:32].T @ bm[16:40])                   # y_im - d_im
        u = xa[8:24]                                       # [Xi; Xr]
        g1 = rnd(u @ rt)
        g2 = rnd(u @ rb)
        w = rnd(a3 @ np.vstack([w, w, g1, g2]))
        wn = np.clip(-w[0:8], -32768, 32767)               # VSUB 0 - Wi
        e_pow = (rt.astype(float) ** 2 + rb.astype(float) ** 2).sum(axis=0)[:nb]
        d_pow = (xa[0:nb].astype(float) ** 2 + xa[24:24 + nb].astype(float) ** 2).sum(axis=1)
        nmse[k] = e_pow / np.maximum(d_pow, 1.0)
        hist[k] = w
    return w, nmse, hist


def model_float(x, d, mu, lc, nblk):
    """complex Block-LMS in floating point (same data, same step size)"""
    nb = d.shape[0]
    w = np.zeros((ANT, nb), complex)
    nmse = np.zeros((nblk, nb))
    for k in range(nblk):
        c = slice(k * lc, (k + 1) * lc)
        xb, db_ = x[:, c], d[:, c]
        e = db_ - w.conj().T @ xb                          # nb x lc
        nmse[k] = (np.abs(e) ** 2).sum(axis=1) / np.maximum((np.abs(db_) ** 2).sum(axis=1), 1e-30)
        w = w + mu * xb @ e.conj().T
    return w, nmse


def wiener(x, d):
    """MMSE weights for the whole record: w = R^-1 p"""
    n = x.shape[1]
    r = x @ x.conj().T / n
    p = x @ d.conj().T / n
    return np.linalg.solve(r, p)


def w_complex(w_int, nb):
    """16 x 8 int (rows Wi, Wr) -> 8 x nb complex"""
    return (w_int[8:16, :nb] + 1j * w_int[0:8, :nb]) / 32768.0


def sinr_db(w, src_steer, src_pow, src_beam, noise_pow):
    """output SINR of every beam (w: 8 x nb complex, data scale cancels)"""
    out = []
    for b in range(w.shape[1]):
        h = np.array([w[:, b].conj() @ a for a in src_steer])
        p = src_pow * np.abs(h) ** 2
        own = p[src_beam == b].sum()
        rest = p[src_beam != b].sum() + noise_pow * np.vdot(w[:, b], w[:, b]).real
        out.append(db(own / max(rest, 1e-30)))
    return np.array(out)


# --------------------------------------------------------------- output
def c_array(name, vals, per_line=16, ctype="int16_t", attr="", width=6):
    vals = list(vals)
    lines = []
    for i in range(0, len(vals), per_line):
        lines.append("    " + ",".join(f"{int(v):{width}d}" for v in vals[i:i + per_line]))
    return (f"static const {ctype} {name}[{len(vals)}]{attr} = {{\n" +
            ",\n".join(lines) + "\n};\n")


def load_file(path):
    if path.lower().endswith(".mat"):
        from scipy.io import loadmat                      # only needed for .mat
        f = loadmat(path)
    else:
        f = dict(np.load(path))
    x = np.atleast_2d(np.asarray(f["X"])).astype(complex)
    d = np.atleast_2d(np.asarray(f["D"])).astype(complex)
    if x.shape[0] != ANT and x.shape[1] == ANT:
        x = x.T
    if d.shape[0] > BEAMS_MAX and d.shape[1] <= BEAMS_MAX:
        d = d.T
    users = np.ravel(f["user_deg"]).astype(float) if "user_deg" in f else np.array([])
    jams = np.ravel(f["jam_deg"]).astype(float) if "jam_deg" in f else np.array([])
    return x, d, users, jams


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--users", default="-45,-15,10,40",
                    help="user angles in degrees, one beam each (1..8), e.g. --users=-45,-15,10,40")
    ap.add_argument("--jammers", default="25", help="jammer angles in degrees ('' = none)")
    ap.add_argument("--snr", type=float, default=20.0, help="SNR of each user per antenna, dB")
    ap.add_argument("--jsr", type=float, default=10.0, help="jammer power relative to one user, dB")
    ap.add_argument("--block", "-L", type=int, default=32, help="snapshots per block (multiple of 8, <= 32)")
    ap.add_argument("--blocks", "-B", type=int, default=150, help="number of blocks (<= 255)")
    ap.add_argument("--mu", type=float, default=None, help="step size (default: automatic)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--from-file", default=None, help=".mat or .npz with X (8 x N) and D (B x N)")
    ap.add_argument("--out", default="bf_data.h")
    ap.add_argument("--npz", default="bf_ref.npz")
    ap.add_argument("--plot", action="store_true", help="show the model plots (plot_bf.py)")
    a = ap.parse_args()

    lc, nblk = a.block, a.blocks
    if lc % 8 or not 8 <= lc <= LC_MAX:
        raise SystemExit(f"--block must be a multiple of 8 between 8 and {LC_MAX}")
    if not 1 <= nblk <= LOOP_MAX:
        raise SystemExit(f"--blocks must be 1..{LOOP_MAX} (one hardware LOOP)")
    rng = np.random.default_rng(a.seed)
    nsamp = lc * nblk

    if a.from_file:
        x, s, users, jams = load_file(a.from_file)
        if x.shape[0] != ANT:
            raise SystemExit(f"X must have {ANT} rows (antennas), got {x.shape}")
        if not 1 <= s.shape[0] <= BEAMS_MAX:
            raise SystemExit(f"D must have 1..{BEAMS_MAX} rows (beams), got {s.shape}")
        n_avail = min(x.shape[1], s.shape[1])
        if n_avail < nsamp:
            nblk = n_avail // lc
            nsamp = nblk * lc
            print(f"note: the file has {n_avail} snapshots, using {nblk} blocks")
            if nblk < 1:
                raise SystemExit("not enough snapshots for one block")
        x, s = x[:, :nsamp], s[:, :nsamp]
        src_deg = np.concatenate([users, jams]) if len(users) == s.shape[0] else np.array([])
        src_beam = (np.concatenate([np.arange(len(users)), -np.ones(len(jams), int)])
                    if len(src_deg) else np.array([], int))
        src_pow = np.array([])
        noise_pow = 0.0
        scene = f"file {os.path.basename(a.from_file)}"
    else:
        users, jams = parse_list(a.users), parse_list(a.jammers)
        if not 1 <= len(users) <= BEAMS_MAX:
            raise SystemExit(f"--users: 1..{BEAMS_MAX} angles")
        if any(abs(v) >= 90 for v in users + jams):
            raise SystemExit("angles must be between -90 and 90 degrees")
        x, s, src_deg, src_beam, src_pow, noise_pow = make_scene(users, jams, a.snr, a.jsr, nsamp, rng)
        scene = (f"users {users} deg, jammers {jams} deg, SNR {a.snr:g} dB, "
                 f"jammer {a.jsr:g} dB above a user")
    nb = s.shape[0]

    # ---------------- scaling: antenna samples peak 0.5, weights about 0.5 at most
    cx = 0.5 / max(np.max(np.abs(x.real)), np.max(np.abs(x.imag)), 1e-12)
    xs = x * cx
    s_rms = s / np.sqrt(np.maximum(np.mean(np.abs(s) ** 2, axis=1, keepdims=True), 1e-30))
    w1 = wiener(xs, s_rms)                                  # weights for unit-power pilots
    wmax = max(np.max(np.abs(w1.real)), np.max(np.abs(w1.imag)), 1e-12)
    smax = max(np.max(np.abs(s_rms.real)), np.max(np.abs(s_rms.imag)), 1e-12)
    cd = min(0.5 / wmax, 0.7 / smax)
    ds = s_rms * cd

    xq_re, xq_im = q15(xs.real), q15(xs.imag)
    dq_re, dq_im = q15(ds.real), q15(ds.imag)
    blocks = build_blocks(xq_re, xq_im, dq_re, dq_im, lc, nblk)
    xf = (xq_re + 1j * xq_im) / 32768.0                     # what the hardware sees
    df = (dq_re + 1j * dq_im) / 32768.0

    # ---------------- step size: mu * LC * trace(R) = 1 (block LMS is stable below 2,
    # since the largest eigenvalue of R is at most its trace)
    tr = float(np.mean(np.sum(np.abs(xf) ** 2, axis=0)))
    mu = a.mu if a.mu is not None else 1.0 / (lc * tr)
    muq = int(round(mu * 32768))
    if not 1 <= muq <= 32767:
        raise SystemExit(f"mu={mu:g} is outside the Q15 range; choose another --mu")
    mu = muq / 32768.0

    # ---------------- models
    w_fix, nmse_fix, w_hist = model_fixed(blocks, muq, nb)
    w_flt, nmse_flt = model_float(xf, df, mu, lc, nblk)
    w_opt = wiener(xf, df)
    nmse_opt = (np.mean(np.abs(df - w_opt.conj().T @ xf) ** 2, axis=1) /
                np.mean(np.abs(df) ** 2, axis=1))
    wc_fix = w_complex(w_fix, nb)

    # source list for the board's gain / SINR table (power in the scaled units)
    src_steer = np.array([steer(v) for v in src_deg]) if len(src_deg) else np.zeros((0, ANT))
    have_scene = len(src_pow) == len(src_deg) and len(src_deg) > 0
    src_pow_s = src_pow * cx * cx if have_scene else np.zeros(len(src_deg))
    noise_s = noise_pow * cx * cx
    if have_scene:
        sinr_fix = sinr_db(wc_fix, src_steer, src_pow_s, src_beam, noise_s)
        sinr_opt = sinr_db(w_opt, src_steer, src_pow_s, src_beam, noise_s)
        sinr_in = np.array([db(src_pow_s[src_beam == b].sum() /
                               (src_pow_s[src_beam != b].sum() + noise_s)) for b in range(nb)])

    # ---------------- bf_data.h
    with open(a.out, "w", encoding="ascii") as f:
        f.write("/* generated by gen_bf_data.py - do not edit */\n")
        f.write(f"/* {scene}, seed {a.seed}, mu {mu:.6f} */\n")
        f.write("#ifndef BF_DATA_H\n#define BF_DATA_H\n#include <stdint.h>\n\n")
        defs = [("BF_ANT", ANT, "antennas: rows 8..15 = Im x, 16..23 = Re x"),
                ("BF_BEAMS", nb, "beams with a pilot (columns 0..BF_BEAMS-1)"),
                ("BF_LC", lc, "snapshots per block"),
                ("BF_BLOCKS", nblk, "blocks (one weight update each)"),
                ("BF_MU_Q15", muq, "step size mu in Q15"),
                ("BF_NSRC", len(src_deg), "sources with a known angle (users, jammers)"),
                ("BF_HAVE_SCENE", 1 if have_scene else 0, "source powers known (generated scene)")]
        for name, val, text in defs:
            f.write(f"#define {name:<15} {val:<6d} /* {text} */\n")
        f.write(f"#define BF_BLOCK_VALUES ({ROWS_PER_BLOCK} * BF_LC)\n\n")
        f.write("/* blocks: 32 rows of BF_LC values = Re d (8), Im x (8), Re x (8), Im d (8) */\n")
        f.write(c_array("bf_xaug", blocks.reshape(-1), per_line=32, width=1,
                        attr=" __attribute__((aligned(64)))"))
        f.write("\n/* sources: angle in 0.1 degree, beam index (-1 = jammer), power per antenna\n"
                "   (in the scaled units of the data), steering vectors (Q15: re, im per antenna) */\n")
        f.write(c_array("bf_src_deg10", np.round(np.asarray(src_deg) * 10) if len(src_deg) else [0]))
        f.write(c_array("bf_src_beam", src_beam if len(src_beam) else [0], ctype="int8_t"))
        f.write(f"static const double bf_src_pow[{max(len(src_deg), 1)}] = {{ " +
                ", ".join(f"{v:.9e}" for v in (src_pow_s if len(src_deg) else [0.0])) + " };\n")
        f.write(f"static const double bf_noise_pow = {noise_s:.9e};\n")
        st = np.zeros((max(len(src_deg), 1), 2 * ANT))
        if len(src_deg):
            st[:, 0::2] = src_steer.real
            st[:, 1::2] = src_steer.imag
        f.write(c_array("bf_steer", np.clip(np.round(st.reshape(-1) * 32767), -32767, 32767)))
        f.write("\n/* expected final weights from the bit-exact model: 16 rows (Im w of\n"
                "   antennas 0..7, then Re w) x 8 beams, as Matrix C rows after the update */\n")
        f.write(c_array("bf_w_expect", w_fix.reshape(-1), per_line=8))
        f.write("\n#endif\n")

    # ---------------- bf_ref.npz (for plot_bf.py)
    np.savez_compressed(
        a.npz, x=xf, d=df, lc=lc, nblk=nblk, nb=nb, muq=muq, mu=mu, scene=scene,
        src_deg=np.asarray(src_deg, float), src_beam=np.asarray(src_beam, int),
        src_pow=src_pow_s, noise_pow=noise_s, have_scene=have_scene,
        w_fix_int=w_fix, w_fix=wc_fix, w_hist=w_hist, nmse_fix=nmse_fix,
        w_flt=w_flt, nmse_flt=nmse_flt, w_opt=w_opt, nmse_opt=nmse_opt)

    # ---------------- summary
    size_kb = blocks.size * 2 / 1024
    print(f"wrote {a.out} ({size_kb:.0f} KB of block data) and {a.npz}")
    print(f"{scene}")
    print(f"{ANT} antennas, {nb} beam(s), block {lc} snapshots x {nblk} blocks, "
          f"mu {mu:.6f} (Q15 {muq}), data scale {cx:.4g}, pilot scale {cd:.4g}")
    print("beam   NMSE last block (dB)          output SINR (dB)")
    print("       fixed   float   Wiener        input   fixed   Wiener")
    for b in range(nb):
        tail = max(1, nblk // 10)
        line = (f"{b:4d}  {db(np.mean(nmse_fix[-tail:, b])):6.1f}  {db(np.mean(nmse_flt[-tail:, b])):6.1f}"
                f"  {db(nmse_opt[b]):6.1f}")
        if have_scene:
            line += f"        {sinr_in[b]:6.1f}  {sinr_fix[b]:6.1f}  {sinr_opt[b]:6.1f}"
        print(line)
    print(f"max |w| component {np.max(np.abs(w_fix)) / 32768:.3f} (Q15 limit 1.0)")
    if a.plot:
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        import plot_bf
        plot_bf.show(a.npz, None, save=None)


if __name__ == "__main__":
    main()
