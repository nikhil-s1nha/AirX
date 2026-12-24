#!/usr/bin/env python3
"""A/B/A/B/A comparison of two gain sets on the restrained stand, using the firmware's leancheck.

    # fixed comparison, 5 runs, 90 s rest between runs, Hold 7.25 %
    python3 host/ab_test.py /dev/cu.usbmodem11201 --a p7.5 d0.62 --b p6 d0.368

    # type your own values (stays in the prompt after the A/B run)
    python3 host/ab_test.py /dev/cu.usbmodem11201 -i
        p6.5        set the custom P          d0.39      set the custom D
        run         one leancheck with the custom P/D (also: just press Enter)
        a p7.5 d0.6 define A                  b p6 d0.37 define B
        abab        A B A B A with a rest between runs
        quit

The same safety rules as auto_tune.py apply: hand on the motor power kill, stand strapped down,
and the firmware stops the motor itself at the end of each leancheck. Alternating A and B spreads
battery sag and warm-up evenly over both sets, so differences between them are not just drift.
"""
import argparse
import datetime as dt
import os
import re
import sys
import time

import auto_tune as at
from auto_tune import S


def parse_pd(tokens, default_kp, default_kd):
    """Accept 'p6.5', 'p 6.5', 'd0.39', 'kp=6.5' ... in any order."""
    text = " ".join(tokens).lower().replace("=", "")
    kp, kd = default_kp, default_kd
    m = re.search(r"k?p\s*(-?\d+\.?\d*)", text)
    if m:
        kp = float(m.group(1))
    m = re.search(r"k?d\s*(-?\d+\.?\d*)", text)
    if m:
        kd = float(m.group(1))
    return kp, kd


def mean(xs):
    return sum(xs) / len(xs) if xs else float("nan")


class Bench:
    def __init__(self, rig, args, outdir):
        self.rig, self.args, self.outdir = rig, args, outdir
        self.rows = []
        self.custom = [args.start_kp, args.start_kd]

    def rest(self):
        n = int(self.args.rest)
        if n <= 0:
            return
        print(f"    resting {n} s for the battery to recover (motor off) ...", flush=True)
        for left in range(n, 0, -1):
            if left % 15 == 0 or left <= 3:
                print(f"      {left} s", flush=True)
            time.sleep(1)

    def run_one(self, label, kp, kd):
        a = self.args
        p = dict(tkpy=kp, tkdy=kd, sglpf=a.lpf)
        n = len(self.rows) + 1
        print(f"\n[{n}] {label}: kp {kp:g}  kd {kd:g}  gyro filter {a.lpf:g} Hz  Hold {a.hold:g} %  -> leancheck {a.target:g}",
              flush=True)
        try:
            m, fw = self.rig.trial(p)
        except at.LinkError as e:
            if not self.rig.link.alive:
                raise                          # link lost: never go on to the next run
            print(f"    refused/failed: {e}")
            self.rig.safe_stop()
            m = at.analyze([], [], a.target)
            m["flag"], fw = "refused", {}
        row = dict(trial=n, label=label, kp=kp, kd=kd, **m, **fw)
        self.rows.append(row)
        print(f"    cost {m['cost']:.3f}  shake-before {m['idle_sd']} deg  held {m['hold_mean']} +/- {m['hold_sd']} deg  reached {m['reach']}  overshoot {m['over']}  final err {m['final_err']} deg  "
              f"ring {m['ring']} deg  vane chatter {m['vane_hf']} deg  limited {m['sat']}  {m['flag'] or 'ok'}")
        if fw.get("note"):
            print(f"    note: {fw['note']}")
        return row

    def abab(self, A, B, pattern="ABABA"):
        sets = {"A": A, "B": B}
        for i, ch in enumerate(pattern):
            if i:
                self.rest()
            kp, kd = sets[ch]
            self.run_one(ch, kp, kd)
        self.summary(A, B)

    def summary(self, A, B):
        print("\n=== A/B result ===")
        verdict = {}
        for ch, (kp, kd) in (("A", A), ("B", B)):
            rs = [r for r in self.rows if r["label"] == ch and r["flag"] != "refused"]
            if not rs:
                continue
            verdict[ch] = mean([r["cost"] for r in rs])
            print(f"  {ch}: kp {kp:g} kd {kd:g}  runs {len(rs)}  cost {[round(r['cost'], 2) for r in rs]} mean {verdict[ch]:.3f}"
                  f"\n      reach {mean([r['reach'] for r in rs]):.2f}  final err {mean([r['final_err'] for r in rs]):.2f} deg"
                  f"  ring {mean([r['ring'] for r in rs]):.2f} deg  chatter {mean([r['vane_hf'] for r in rs]):.2f} deg"
                  f"  ringing/flagged {sum(1 for r in rs if r['flag'])}/{len(rs)}")
        if len(verdict) == 2:
            win = min(verdict, key=verdict.get)
            lose = "B" if win == "A" else "A"
            wr = [r["cost"] for r in self.rows if r["label"] == win]
            lr = [r["cost"] for r in self.rows if r["label"] == lose]
            # The runs of the better set should all beat the mean of the worse set to call it clear.
            clear = max(wr) < mean(lr)
            print(f"  -> {win} is better by {verdict[lose] - verdict[win]:.3f} cost"
                  f"{' (every run of ' + win + ' beat the mean of ' + lose + ')' if clear else ' but the runs overlap: treat it as a tie unless you repeat it'}")
        self.save()

    def save(self):
        import csv
        keys = sorted({k for r in self.rows for k in r})
        with open(os.path.join(self.outdir, "ab_results.csv"), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=keys)
            w.writeheader()
            w.writerows(self.rows)


def repl(bench, A, B):
    a = bench.args
    print(__doc__.split("\n\n")[1] if False else "type p6.5 / d0.39 to set the custom values, Enter or 'run' to test, 'abab', 'quit'")
    while True:
        kp, kd = bench.custom
        try:
            line = input(f"custom p{kp:g} d{kd:g} (A p{A[0]:g} d{A[1]:g}, B p{B[0]:g} d{B[1]:g}) > ").strip().lower()
        except EOFError:
            return
        if line in ("q", "quit", "exit"):
            return
        if line in ("", "run", "r", "go"):
            bench.run_one("custom", kp, kd)
            bench.save()
            continue
        if line.startswith("abab"):
            bench.abab(A, B)
            continue
        if line[0] in "ab" and line[1:2] in (" ", "") and len(line) > 1:
            kp2, kd2 = parse_pd(line[1:].split(), *(A if line[0] == "a" else B))
            if line[0] == "a":
                A = (kp2, kd2)
            else:
                B = (kp2, kd2)
            continue
        if re.match(r"^(k?p|k?d)\s*=?\s*-?\d", line):
            kp2, kd2 = parse_pd(line.split(), kp, kd)
            if not (0 < kp2 <= a.max_kp and 0.05 <= kd2 <= a.max_kd):
                print(f"  out of range (kp 0..{a.max_kp:g}, kd 0.05..{a.max_kd:g}); not changed")
                continue
            bench.custom = [kp2, kd2]
            continue
        print("  ?  p6.5 | d0.39 | run | a p7.5 d0.6 | b p6 d0.37 | abab | quit")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?", default=S.PORT)
    ap.add_argument("--a", nargs="+", default=[f"p{S.A_P:g}", f"d{S.A_D:g}"], help="set A, e.g. p7.5 d0.62")
    ap.add_argument("--b", nargs="+", default=[f"p{S.B_P:g}", f"d{S.B_D:g}"], help="set B, e.g. p6 d0.368")
    ap.add_argument("--pattern", default=getattr(S, "PATTERN", "ABABA"), help="run order (default ABABA, 5 runs; max 12)")
    ap.add_argument("--hold", type=float, default=S.HOLD, help="Hold percent (7.25 = 1450 us)")
    ap.add_argument("--rest", type=float, default=float(getattr(S, "REST", 90)), help="seconds between runs, motor off, for battery sag to recover")
    ap.add_argument("--target", type=float, default=S.TARGET)
    ap.add_argument("--direction", choices=("v1", "v2", "v3", "v4"), default=S.DIRECTION)
    ap.add_argument("--lpf", type=float, default=S.GYRO_FILTER, help="gyro filter, Hz")
    ap.add_argument("--vlim", type=float, default=S.VANE_LIMIT)
    ap.add_argument("--vanehz", type=int)
    ap.add_argument("--arm-wait", type=float, default=3.5)
    ap.add_argument("--settle", type=float, default=2.0)
    ap.add_argument("--cooldown", type=float, default=0.0)
    ap.add_argument("--abort-lean", type=float, default=25.0)
    ap.add_argument("--no-level", action="store_true")
    ap.add_argument("--max-kp", type=float, default=20.0)
    ap.add_argument("--max-kd", type=float, default=5.0)
    ap.add_argument("--lpf-min", type=float, default=8.0)
    ap.add_argument("--lpf-max", type=float, default=25.0)
    ap.add_argument("-i", "--interactive", action="store_true", help="prompt for your own p/d values")
    ap.add_argument("--no-ab", action="store_true", help="with -i: skip the automatic A/B run")
    ap.add_argument("--yes", action="store_true", help="skip the GO prompt (hand on the kill anyway)")
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--out")
    args = ap.parse_args()
    args.start_kp = args.start_kd = None

    if len(args.pattern) > 12 or set(args.pattern.upper()) - set("AB"):
        sys.exit("--pattern: letters A and B only, at most 12 runs")
    args.pattern = args.pattern.upper()
    A = parse_pd(args.a, 0, 0)
    B = parse_pd(args.b, 0, 0)
    for name, (kp, kd) in (("A", A), ("B", B)):
        if not (0 < kp <= args.max_kp and 0.05 <= kd <= args.max_kd):
            sys.exit(f"{name}: kp {kp:g} / kd {kd:g} out of range (kp 0..{args.max_kp:g}, kd 0.05..{args.max_kd:g})")
    if not 5.0 <= args.hold <= 10.0:
        sys.exit("--hold must be 5..10 %")

    outdir = args.out or "abtest_" + dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    os.makedirs(outdir, exist_ok=True)
    raw = os.path.join(outdir, "raw.log")
    link = at.SimLink(args.port, raw) if args.sim else at.Link(args.port, raw)
    rig = at.Rig(link, args)
    bench = Bench(rig, args, outdir)

    runs = len(args.pattern)
    est = runs * (7 + args.arm_wait + args.settle + 4) + (runs - 1) * args.rest
    print(f"""
A/B TEST  A: kp {A[0]:g} kd {A[1]:g}    B: kp {B[0]:g} kd {B[1]:g}    order {args.pattern}
  Hold {args.hold:g} %, lean {args.target:g} deg toward {args.direction.upper()}, gyro filter {args.lpf:g} Hz
  {runs} spin-ups, {args.rest:g} s rest between them, about {est / 60:.0f} min    results: {outdir}
  * the stand is strapped down, free to lean, and upright; the fan is not spinning yet
  * your hand is on the motor power kill the whole time""")
    if not args.sim and not args.yes and input("Type GO to start: ").strip().upper() != "GO":
        link.close()
        return
    try:
        rig.zero_gyro()
        print("gyro zeroed")
        cur = rig.read_params()
        for k in rig.orig:
            rig.orig[k] = cur.get(k, rig.orig[k])
        rig.set_vane_limits(args)
        args.start_kp, args.start_kd = A
        bench.custom = list(A)
        if not (args.interactive and args.no_ab):
            bench.abab(A, B, args.pattern)
        if args.interactive:
            repl(bench, A, B)
    except KeyboardInterrupt:
        print("\nCtrl-C: stopping")
        rig.safe_stop()
        if bench.rows:
            bench.summary(A, B)
    except at.LinkError as e:
        print(f"\nERROR: {e}")
        rig.safe_stop()
        if bench.rows:
            bench.summary(A, B)
        link.close()
        sys.exit(1)
    # restore the gains the stand had when we started (the stand resets them at reboot anyway)
    try:
        for k, v in rig.orig.items():
            link.cmd(f"cfg {k} {v:g}", rf"^# TPAR {k} ")
    except Exception:                         # noqa: BLE001
        pass
    link.close()


if __name__ == "__main__":
    main()
