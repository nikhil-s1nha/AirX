#!/usr/bin/env python3
"""Time-series view of leancheck runs from raw.log (commission_*, autotune_*, abtest_* folders).

  python3 host/trace.py [folder ...] [--png-dir DIR] [--run N]

Segments each folder's raw.log at '# LEANCHECK start' events and prints one line per run
(lean oscillation, step lag, held level, vane saturation, link drops) plus a PNG per run.
Stdlib only; matplotlib is optional (no PNG without it). Reads files only, touches no hardware.
"""
import argparse
import cmath
import glob
import math
import os
import re
import sys

START = re.compile(r"LEANCHECK start: ([\d.]+) deg toward V(\d); body ([XY]) Kp ([\d.]+) Kd ([\d.]+)")


def parse(path):
    """-> (A rows, B rows, events). A: (host, t_ms_s, mode, tx, ty, wx, wy, tlx, tly) deg/raw; B: (host, t, [deg1..4], alloc)."""
    A, B, E = [], [], []
    for ln in open(path, errors="replace"):
        h, _, s = ln.rstrip("\n").partition(" ")
        try:
            host = float(h)
            if s.startswith("#"):
                E.append((host, s))
                continue
            p = s.split(",")
            if p[0] == "A" and len(p) >= 16:
                A.append((host, int(p[1]) / 1000, p[2], int(p[3]) / 10, int(p[4]) / 10, int(p[6]), int(p[7]),
                          int(p[13]) / 10, int(p[14]) / 10))
            elif p[0] == "B" and len(p) >= 17:
                B.append((host, int(p[1]) / 1000, [int(p[k]) / 1000 for k in range(12, 16)], int(p[16]) / 1000))
        except (ValueError, IndexError):
            pass
    return A, B, E


def lean_axis(n):
    """Same convention as auto_tune.direction_info/Rig.trial: V1/V3 lean along x (ty), V2/V4 along y (-tx); V3/V4 negate."""
    axis = 1 if n in (2, 4) else 0
    return axis, (-1.0 if n in (3, 4) else 1.0)


def dft_peak(ts, ys, fmax=12.0):
    """Hann-windowed DFT of the linearly detrended signal on a uniform resample. -> (freq Hz, amplitude, window s, resolvable)."""
    if len(ts) < 12 or ts[-1] - ts[0] < 0.5:
        return None, None, (ts[-1] - ts[0]) if ts else 0, False
    T, n = ts[-1] - ts[0], len(ts)
    dt = T / (n - 1)
    mt, my = sum(ts) / n, sum(ys) / n
    sl = sum((t - mt) * (y - my) for t, y in zip(ts, ys)) / (sum((t - mt) ** 2 for t in ts) or 1)
    z = [y - my - sl * (t - mt) for t, y in zip(ts, ys)]
    w = [0.5 - 0.5 * math.cos(2 * math.pi * i / (n - 1)) for i in range(n)]
    best = (0, 0)
    for k in range(int(0.3 / 0.05), int(min(fmax, 0.5 / dt) / 0.05)):
        f = k * 0.05
        c = abs(sum(zi * wi * cmath.exp(-2j * math.pi * f * i * dt) for i, (zi, wi) in enumerate(zip(z, w))))
        amp = 2 * c / sum(w)
        if amp > best[1]:
            best = (f, amp)
    f, amp = best
    return f, amp, T, f * T >= 3          # need >= 3 cycles in the window to trust the frequency


def resample(ts, ys, dt=0.02):
    out_t, out_y, j, t = [], [], 0, ts[0]
    while t <= ts[-1]:
        while j < len(ts) - 2 and ts[j + 1] < t:
            j += 1
        a = (t - ts[j]) / ((ts[j + 1] - ts[j]) or 1)
        out_t.append(t)
        out_y.append(ys[j] + a * (ys[j + 1] - ys[j]))
        t += dt
    return out_t, out_y


def smooth(ys, k):
    return [sum(ys[max(0, i - k):i + k + 1]) / len(ys[max(0, i - k):i + k + 1]) for i in range(len(ys))]


def analyse(run, A, B, lim):
    n, tgt = run["n"], run["target"]
    axis, sign = lean_axis(n)
    r = run["r"] = {}
    t = [a[1] for a in A]
    lean = [sign * (a[4] if axis == 0 else -a[3]) for a in A]
    tg = [sign * (a[7] if axis == 0 else a[8]) for a in A]
    run.update(t=t, lean=lean, tg=tg, wx=[a[5] for a in A], wy=[a[6] for a in A], axis=axis)
    if len(A) < 40 or max(tg, default=0) < 0.3 * tgt:
        r["flag"] = "no-data/short"
        return
    tmax = max(tg)
    i_on = next(i for i, v in enumerate(tg) if v > 0.05)
    while i_on > 0 and tg[i_on - 1] > 0.05:
        i_on -= 1
    t_on = t[max(i_on - 1, 0)]                         # ramp start
    i_full = next(i for i, v in enumerate(tg) if v >= 0.95 * tmax)
    i_off = next((i for i in range(i_full, len(tg)) if tg[i] < 0.5 * tmax), len(tg) - 1)
    t_full, t_off = t[i_full], t[i_off]
    r.update(t_on=t_on, t_off=t_off, tmax=tmax)
    # idle (before the step) and hold windows
    idle = [(a, b) for a, b in zip(t, lean) if t_on - 3 <= a < t_on]
    hold = [(a, b) for a, b in zip(t, lean) if t_full + 0.5 <= a <= t_off]
    for name, seg in (("idle", idle), ("hold", hold)):
        if len(seg) > 12:
            rt, ry = resample([s[0] for s in seg], [s[1] for s in seg])
            r[name] = dft_peak(rt, ry)
        else:
            r[name] = (None, None, 0, False)
    held = sum(b for _, b in hold) / len(hold) if hold else None
    r["held"] = held
    r["held_pct"] = 100 * held / tmax if held is not None else None
    r["peak_pct"] = 100 * max(b for a, b in zip(t, lean) if t_on <= a <= t_off + 0.3) / tmax
    # step lag: smoothed lean crossing 10% / 63% of the held level
    sm = smooth(lean, 2)
    base = sum(b for a, b in zip(t, lean) if t_on - 1 <= a < t_on) / max(1, sum(1 for a in t if t_on - 1 <= a < t_on))
    for key, frac in (("lag10", 0.10), ("lag63", 0.63)):
        r[key] = None
        if held is not None and held - base > 0.5:
            lvl = base + frac * (held - base)
            for a, b in zip(t, sm):
                if t_on <= a <= t_off and b >= lvl:
                    r[key] = a - t_on
                    break
    # damping after the return step: successive peaks of |lean - final|
    fin = [b for a, b in zip(t, lean) if a >= t[-1] - 0.5]
    post = [(a, b) for a, b in zip(t, sm) if a >= t_off]
    r["decay"] = None
    if fin and len(post) > 5:
        f0 = sum(fin) / len(fin)
        pk = [abs(post[i][1] - f0) for i in range(1, len(post) - 1)
              if (post[i][1] - post[i - 1][1]) * (post[i + 1][1] - post[i][1]) < 0 and abs(post[i][1] - f0) > 0.3]
        if len(pk) >= 2:
            r["decay"] = pk[1] / pk[0]
        r["post_peaks"] = len(pk)
    # vanes
    if B:
        tb = [b[1] for b in B]
        pair = (0, 2) if axis == 0 else (1, 3)
        sat = [0, 0, 0, 0]
        for b in B:
            for v in range(4):
                if abs(b[2][v]) >= 0.98 * lim[v]:
                    sat[v] += 1
        v = max(range(4), key=lambda i: sat[i])
        r["sat"] = 100 * sat[v] / len(B)
        r["sat_v"] = f"V{v + 1}" if sat[v] else "-"
        r["alloc_min"] = min(b[3] for b in B)
        rate = 0.0
        for v2 in pair:
            for b0, b1 in zip(B, B[1:]):
                if 0 < b1[1] - b0[1] < 0.5:
                    rate = max(rate, abs(b1[2][v2] - b0[2][v2]) / (b1[1] - b0[1]))
        r["vrate"] = rate
        run["tb"], run["vanes"] = tb, [b[2] for b in B]


def segment(A, B, E):
    starts = [(h, START.search(s)) for h, s in E if "LEANCHECK start" in s]
    lost = [h for h, s in E if "link LOST" in s]
    ends = [h for h, s in E if "LEANCHECK return" in s or "LEANCHECK result" in s]
    runs = []
    for i, (h0, m) in enumerate(starts):
        if not m:
            continue
        h1 = starts[i + 1][0] - 0.5 if i + 1 < len(starts) else h0 + 12
        h1 = min(h1, h0 + 12)
        res = [e for e in ends if h0 < e <= h1]
        lo, hi = h0 - 3.5, (max(res) + 1.0 if res else h1)
        for j in range(1, len(A)):                      # MKR clock gaps split a window too
            if lo <= A[j][0] <= hi and A[j][1] - A[j - 1][1] > 1.5:
                hi = A[j - 1][0]
                break
        Aw = [a for a in A if lo <= a[0] <= hi]
        Bw = [b for b in B if lo <= b[0] <= hi]
        runs.append(dict(i=len(runs) + 1, n=int(m.group(2)), target=float(m.group(1)), body=m.group(3),
                         kp=float(m.group(4)), kd=float(m.group(5)), h0=h0, finished=bool(res),
                         invalid=any(lo <= x <= (max(res) + 0.2 if res else hi + 0.5) for x in lost), A=Aw, B=Bw))
    return runs


def plot(run, path):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return False
    r, t = run["r"], run["t"]
    fig, ax = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    ax[0].plot(t, run["lean"], label="lean")
    ax[0].plot(t, run["tg"], "--", label="target")
    ax[0].set_ylabel("deg")
    ax[1].set_ylabel("vane deg")
    if "tb" in run:
        for v in range(4):
            ax[1].plot(run["tb"], [x[v] for x in run["vanes"]], label=f"V{v + 1}", lw=0.8)
    ax[2].plot(t, run["wx"], label="wx", lw=0.8)
    ax[2].plot(t, run["wy"], label="wy", lw=0.8)
    ax[2].set_ylabel("gyro (raw)")
    ax[2].set_xlabel("MKR time (s)")
    for a in ax:
        a.legend(loc="upper right", fontsize=7)
        a.grid(alpha=0.3)
        if "t_on" in r:
            a.axvline(r["t_on"], color="gray", lw=0.5)
            a.axvline(r["t_off"], color="gray", lw=0.5)
    ax[0].set_title(f"run {run['i']}: V{run['n']} Kp {run['kp']:g} Kd {run['kd']:g}" + ("  INVALID (link lost)" if run["invalid"] else ""))
    fig.tight_layout()
    fig.savefig(path, dpi=90)
    plt.close(fig)
    return True


def fm(x, f="{:.2f}", na="n/a"):
    return na if x is None else f.format(x)


def line(run):
    r = run["r"]
    head = f"[{run['i']}] V{run['n']} Kp {run['kp']:<6g} Kd {run['kd']:<6g}"
    if run["invalid"]:
        return head + " INVALID (stand link LOST during the run; not judged)"
    if "t_on" not in r:
        return head + f" {r.get('flag', 'no data')}"
    h, i = r["hold"], r["idle"]
    fr = lambda x: (fm(x[0], "{:.2f}Hz") + fm(x[1], "/{:.2f}deg") + ("" if x[3] else "(!short)")) if x[0] is not None else "n/a"
    return (head + f" idle {fr(i)} hold {fr(h)} | lag10 {fm(r['lag10'], '{:.2f}s')} lag63 {fm(r['lag63'], '{:.2f}s')}"
            f" | peak {fm(r['peak_pct'], '{:.0f}')}% held {fm(r['held_pct'], '{:.0f}')}% | decay {fm(r['decay'])}"
            f" | sat {fm(r.get('sat'), '{:.1f}')}%{r.get('sat_v', '')} vane-rate {fm(r.get('vrate'), '{:.0f}')}deg/s"
            + ("" if run["finished"] else " | NO RESULT (aborted/short)"))


def detail(run):
    r = run["r"]
    print(f"--- run {run['i']} details ---")
    for k, v in r.items():
        print(f"  {k}: {v}")
    for nm in ("idle", "hold"):
        if nm in r and r[nm][0] is not None:
            f, a, T, ok = r[nm]
            print(f"  {nm}: window {T:.2f}s, resolution ~{1 / T:.2f}Hz, cycles in window {f * T:.1f}" + ("" if ok else "  WARNING: <3 cycles, frequency unreliable"))


def newest():
    c = glob.glob("commission_*/") + glob.glob("autotune_*/") + glob.glob("abtest_*/")
    c = [d for d in c if os.path.exists(os.path.join(d, "raw.log"))]
    return [max(c, key=lambda d: os.path.basename(d.rstrip("/")).split("_", 1)[1])] if c else []


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("folders", nargs="*")
    ap.add_argument("--png-dir")
    ap.add_argument("--run", type=int)
    a = ap.parse_args()
    root = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
    folders = a.folders or [os.path.join(root, os.path.basename(d.rstrip('/'))) for d in (os.chdir(root) or newest())]
    if not folders:
        sys.exit("no run folder with raw.log found")
    for fo in folders:
        path = os.path.join(fo, "raw.log")
        if not os.path.exists(path):
            print(f"{fo}: no raw.log")
            continue
        A, B, E = parse(path)
        lim = [max([abs(b[2][v]) for b in B] or [1]) for v in range(4)]
        runs = segment(A, B, E)
        out = a.png_dir or os.path.join(fo, "trace")
        print(f"== {os.path.basename(os.path.normpath(fo))}: {len(A)} A / {len(B)} B lines, {len(runs)} runs (vane limits seen: "
              + " ".join(f"V{v + 1} {lim[v]:.0f}" for v in range(4)) + " deg)")
        png = None
        for run in runs:
            analyse(run, run.pop("A"), run.pop("B"), lim)
            print(line(run))
            if a.run == run["i"]:
                detail(run)
            if "t" in run and run["t"] and not run["invalid"]:
                os.makedirs(out, exist_ok=True)
                png = plot(run, os.path.join(out, f"run{run['i']}_kp{run['kp']:g}.png"))
        if png is False:
            print("matplotlib not available: no PNGs written")
        elif png:
            print(f"PNGs in {out}")


if __name__ == "__main__":
    main()
