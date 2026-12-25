#!/usr/bin/env python3
"""Commissioning run for the AirX stand: everything we can automate before taking it outside.

    python3 host/commission.py                 # port as in tune.py, rig with the spring, holds 7.25 / 8 / 9 %
    python3 host/commission.py --rig free      # the same on a rig with no spring (also gates on reaching the target)
    python3 host/commission.py --quick         # one thrust only, about a quarter of the spin-ups

What it does, in order (each stage prints PASS / FAIL / SKIPPED and the report says what it did not check):

  1. Preflight   link, IMU stable for 10 s, gyro zero, battery.
  2. Pack sensor (if the A3 divider is fitted) enable it and calibrate it against your meter.
  3. Thrust      (if you have a scale) spin up at each Hold, you type the scale reading, it compares the model.
  4. Edges       per axis (X: V2/V4 leans, Y: V1/V3 leans) at the highest thrust: raise P (D starts at 0.085 * P); when a run stops
                 being calm, raise D (x1.5, then x2.2) first; if no D calms it, that P is the edge. Take 65 % of it.
  5. Verify      the chosen gains, twice at every thrust. Must be calm and repeat within 0.7 deg.
  6. Report      report.md, gains.json, results.csv; the cfg lines, and a pass/fail list.

It does not make the vehicle flight-ready. Yaw, thrust-to-weight, the failsafe, altitude sensing outdoors and the
radio range are listed in the report as NOT CHECKED. A passing report means "the attitude loops are stable on the
stand", nothing more. Hand on the motor kill the whole time.
"""
import argparse
import csv
import datetime as dt
import glob
import json
import os
import re
import select
import sys
import time
from types import SimpleNamespace

import auto_tune as at
from auto_tune import S

LADDER = [3.0, 4.5, 6.75, 8.4, 10.0, 12.0]          # P steps for the edge search
AXES = {"x": ("v4", "X gains (V2/V4 leans)"), "y": ("v1", "Y gains (V1/V3 leans)")}
CALM = dict(shake=0.55, ring=0.5, hold_sd=0.6, chatter=4.5, sat=0.06)


def calm(m):
    """A run counts as calm only if nothing was flagged and every number is inside its limit."""
    if m.get("flag"):
        return False
    try:
        return (m["idle_sd"] <= CALM["shake"] and m["ring"] <= CALM["ring"] and m["hold_wob"] <= CALM["hold_sd"]
                and m["vane_hf"] <= CALM["chatter"] and m["sat"] <= CALM["sat"])
    except TypeError:
        return False


def ask(prompt, default=""):
    got = input(f"  {prompt}" + (f" [{default}]" if default != "" else "") + ": ").strip()
    return got if got else str(default)


def yes(prompt):
    return ask(prompt + " (y/N)", "").lower().startswith("y")


class Commission:
    def __init__(self, rig, args, outdir):
        self.rig, self.args, self.out = rig, args, outdir
        self.rows, self.gates, self.notes = [], [], []
        self.spins = 0
        self.gains = {}
        self.pack_ok = False
        self.thrust_rows = []

    # -- bookkeeping
    def gate(self, name, status, detail=""):
        self.gates.append((name, status, detail))
        print(f"  [{status}] {name}" + (f": {detail}" if detail else ""))

    def rest(self, seconds=None):
        n = int(self.args.rest if seconds is None else seconds)
        for left in range(n, 0, -1):
            if left % 15 == 0 or left <= 3:
                print(f"      rest {left} s", flush=True)
            time.sleep(0.01 if self.rig.sim else 1)

    def battery_break(self):
        lk, a = self.rig.link, self.args
        if self.pack_ok and lk.pack_mv:
            cell = lk.pack_mv / 1000.0 / a.cells
            if cell < a.min_cell:
                input(f"\n  PACK LOW: {lk.pack_mv / 1000:.2f} V = {cell:.2f} V/cell (limit {a.min_cell}). Swap the battery, then press Enter ")
            return
        if self.spins and self.spins % a.battery_every == 0 and not self.rig.sim:
            input(f"\n  {self.spins} spin-ups done. No pack sensor, so swap or check the battery, then press Enter ")

    def run(self, label, axis, hold, kp, kd):
        """One trial. A trial that was refused (usually the radio link dropping at spool-up) says nothing about the
        gains, so it is repeated; after 3 refusals in a row, or 5 in the whole run, the run stops."""
        for attempt in range(3):
            m, row = self._run_once(label if attempt == 0 else f"{label} (retry {attempt})", axis, hold, kp, kd)
            if "refused" not in m.get("flag", ""):
                self.refused_streak = 0
                return m, row
            self.refused_total = getattr(self, "refused_total", 0) + 1
            print("    refused by the stand (not the gains' fault): repeating this setting")
            if self.refused_total >= 5:
                break
        raise at.LinkError("the stand keeps refusing or dropping the link at spool-up (5 failed trials). Check the battery, "
                           "the ESC/BEC supply and the radio before running again; the gains were not judged on these")

    def _run_once(self, label, axis, hold, kp, kd):
        a, rig = self.args, self.rig
        self.battery_break()
        a.direction, a.hold = AXES[axis][0], hold
        p = dict(tkpy=kp, tkdy=kd, sglpf=a.lpf)
        n = len(self.rows) + 1
        print(f"\n[{n}] {label}: {axis.upper()} axis  Hold {hold:g} %  kp {kp:g}  kd {kd:g}  filter {a.lpf:g} Hz")
        self.spins += 1
        try:
            m, fw = rig.trial(p)
        except at.LinkError as e:
            if not rig.link.alive:
                raise
            print(f"    refused/failed: {e}")
            rig.safe_stop()
            m = at.analyze([], [], a.target)
            m["flag"], fw = "refused", {}
        row = dict(trial=n, label=label, axis=axis, hold=hold, kp=kp, kd=kd, calm=int(calm(m)), **m, **fw)
        self.rows.append(row)
        print(f"    shake-before {m['idle_sd']}  held {m['hold_mean']} +/- {m['hold_sd']} (wobble {m['hold_wob']})  ring {m['ring']}  "
              f"chatter {m['vane_hf']}  at cap {m['sat']}" + ("" if a.guided else f"  -> {'CALM' if row['calm'] else 'NOT CALM'} {m['flag'] or ''}"))
        with open(os.path.join(self.out, "results.csv"), "w", newline="") as f:
            cols = sorted({k for r in self.rows for k in r})
            w = csv.DictWriter(f, fieldnames=cols)
            w.writeheader()
            w.writerows(self.rows)
        self.rest()
        return m, row

    # -- stages
    def preflight(self):
        lk, rig = self.rig.link, self.rig
        print("\n== 1. Preflight")
        lk.send("stab off")
        mark = lk.mark()
        t_end = time.monotonic() + (0.2 if rig.sim else 10)
        while time.monotonic() < t_end:
            time.sleep(0.05)
        ev = lk.events_since(mark)
        nolink = [t for t in ev if "no live link" in t]
        if nolink or not lk.state or time.monotonic() - lk.last_rx > 2.0:
            self.gate("link to the stand", "FAIL", "no telemetry from the MKR" + (": " + nolink[0] if nolink else ""))
            raise at.LinkError("no live link to the stand: the MKR is not sending data. Power-cycle the MKR, wait 20 s, "
                               "and check the stand's XIAO is wired to it; nothing was started")
        self.gate("link to the stand", "PASS", f"state {lk.state}")
        lost = [t for t in ev if "IMU lost" in t]
        self.gate("IMU stable for 10 s", "FAIL" if lost else "PASS", f"{len(lost)} 'IMU lost' messages" if lost else "")
        if lost:
            raise at.LinkError("the IMU is dropping out: fix that before any spin-up (check the 3.9.1 build and the wiring)")
        rig.zero_gyro()
        cur = rig.read_params()
        for k in rig.orig:
            rig.orig[k] = cur.get(k, rig.orig[k])
        rig.set_vane_limits(self.args)
        self.gate("gyro zero", "PASS")

    def pack_stage(self):
        print("\n== 2. Pack sensor")
        lk, a = self.rig.link, self.args
        if not yes("Is the A3 pack divider (47k / 4.7k) fitted and wired?"):
            self.gate("pack sensor calibrated", "SKIPPED", "no divider yet: nothing watches the battery")
            return
        try:
            lk.cmd("cfg vsense 1", r"pack sense")
        except at.LinkError as e:
            if not lk.alive:
                raise
            self.gate("pack sensor calibrated", "FAIL", f"no answer to cfg vsense 1 ({e}); continuing without it")
            return
        time.sleep(0.2 if self.rig.sim else 1.5)
        raw = lk.pack_mv
        if not raw:
            lk.send("cfg vsense 0")
            self.gate("pack sensor calibrated", "FAIL", "no reading after cfg vsense 1; sensing turned back OFF")
            return
        print(f"  the stand reads {raw / 1000:.2f} V (raw)")
        meter = float(ask("measure the pack with a meter and type the volts", f"{raw / 1000:.2f}"))
        gain = max(0.8, min(1.2, meter / (raw / 1000.0)))
        lk.send(f"cfg gain {gain:.3f}")
        time.sleep(0.2 if self.rig.sim else 1.5)
        after = (lk.pack_mv or raw) / 1000.0
        ok = abs(after - meter) <= 0.15
        self.pack_ok = ok
        if not ok:
            lk.send("cfg vsense 0")           # a wrong reading must not feed the thrust model
            print("  the reading is still off after calibration: sensing turned back OFF (thrust model uses 22.4 V)")
        self.gate("pack sensor calibrated", "PASS" if ok else "FAIL",
                  f"meter {meter:.2f} V, stand {after:.2f} V (gain {gain:.3f}), {after / a.cells:.2f} V/cell")
        self.notes.append("The pack settings reset at reboot: send `cfg vsense 1` and `cfg gain %.3f` after every boot, "
                          "or bake them in. The firmware has no command to set a low-voltage cutoff yet." % gain)

    def thrust_stage(self):
        print("\n== 3. Thrust against the model")
        if not yes("Do you have a scale under the stand to read thrust?"):
            self.gate("thrust model checked", "SKIPPED", "thrust is unmeasured; the controller's torque scale is unverified")
            return
        rig, lk, a = self.rig, self.rig.link, self.args
        for hold in a.holds:
            rig.stab_off()
            lk.cmd("torque physics", r"^# TCFG ")
            lk.cmd("torque live", r"^# TCFG \d 0 ")
            lk.cmd("stab on", r"^# STAB ON")
            lk.cmd("on", r"^# (ON |already ON)", 3.0)
            rig.sleep(a.arm_wait)
            lk.clear_telemetry()
            lk.send(f"hold {hold:g}")
            rig.sleep(4.0)
            with lk.lock:
                model = lk.b[-1][4] if lk.b else None
            print(f"  fan at Hold {hold:g} %. The controller's thrust estimate is {model if model is None else round(model, 1)} N.")
            print("  type the scale reading in grams and press Enter (15 s):")
            ready = select.select([sys.stdin], [], [], 15)[0] if not rig.sim else []
            reading = sys.stdin.readline().strip() if ready else ""
            rig.safe_stop()
            try:
                grams = float(reading)
                meas = grams / 1000.0 * 9.80665
                ratio = meas / model if model else None
                self.thrust_rows.append(dict(hold=hold, model_N=model, measured_N=round(meas, 2), ratio=ratio))
                print(f"  measured {meas:.1f} N vs model {model:.1f} N: ratio {ratio:.2f}")
            except (ValueError, TypeError):
                print("  no reading taken for this Hold")
            self.rest(20)
        if not self.thrust_rows:
            self.gate("thrust model checked", "SKIPPED", "no readings")
            return
        worst = max(abs(1 - r["ratio"]) for r in self.thrust_rows if r["ratio"])
        self.gate("thrust model checked", "PASS" if worst <= 0.15 else "FAIL",
                  "ratios " + ", ".join(f"{r['hold']:g}%: {r['ratio']:.2f}" for r in self.thrust_rows if r["ratio"]))

    def edge(self, axis, hold):
        """Raise P; when a run stops being calm, raise D (x1.5, then x2.2) before giving up on that P.
        Returns (last calm P, its D/P ratio, first P where no D helped)."""
        a = self.args
        ratio = a.dratio
        last_pass = fail = None
        for kp in [k for k in LADDER if k >= a.start_p]:
            ok = False
            for mult in (1.0, 1.5, 2.2):
                r = min(ratio * mult, 0.25)
                m, row = self.run("edge" if mult == 1.0 else f"edge, D x{mult:g}", axis, hold, kp, round(r * kp, 3))
                if m.get("flag", "").startswith("aborted"):
                    break
                if row["calm"]:
                    ok, ratio = True, r
                    break
            if ok:
                last_pass = kp
            else:
                fail = kp
                break
        if last_pass is None and fail == LADDER[0]:
            m, row = self.run("edge low", axis, hold, 1.5, round(ratio * 1.5, 3))
            if row["calm"]:
                last_pass = 1.5
        self.edge_ratio = ratio
        return last_pass, fail

    def tune_axis(self, axis):
        a = self.args
        print(f"\n== 4. Stability edge: {AXES[axis][1]}")
        hold = max(a.holds)                  # the edge is searched at the highest thrust only; verify covers the rest
        last_pass, fail = self.edge(axis, hold)
        if last_pass is None:
            self.gate(f"{axis.upper()} axis has a calm gain", "FAIL", f"no calm setting found at Hold {hold:g} %")
            return None
        if fail is None:
            kp = round(last_pass * 0.8, 2)
            self.notes.append(f"{axis.upper()} axis: still calm at P {last_pass:g}, the highest step tried, so the real "
                              f"edge is above that; used 80 % of it")
        else:
            kp = round(min(0.65 * fail, last_pass), 2)
        kd = round(self.edge_ratio * kp, 3)
        print(f"  Hold {hold:g} %: calm up to P {last_pass}, fails at {fail}: take P {kp}, D {kd}")
        self.gate(f"{axis.upper()} axis has a calm gain", "PASS", f"edge: calm P {last_pass}, fails {fail}; chosen P {kp}, D {kd}")
        self.gains[axis] = dict(kp=kp, kd=kd, edge_pass=last_pass, edge_fail=fail, edge_hold=hold)
        return kp, kd

    def sweep(self, pairs, axis="x"):
        """Run each (P, D) once, then print a table ranked by how close the hold gets to the target among clean runs."""
        a = self.args
        hold = a.holds[0]
        print(f"\n== Sweep: {AXES[axis][1]} at Hold {hold:g} %, {len(pairs)} runs, {a.rest:g} s rests")
        rows = []
        for kp, kd in pairs:
            m, row = self.run("sweep", axis, hold, kp, kd)
            clean = (m["idle_sd"] <= CALM["shake"] and m["ring"] <= CALM["ring"] and m["hold_wob"] <= CALM["hold_sd"]
                     and m["vane_hf"] <= CALM["chatter"] and m["sat"] <= CALM["sat"] and not m.get("flag"))
            rows.append((kp, kd, m, clean))
        print("\n  P      D     reach  held   wobble  shake  ring  chatter  at cap  verdict")
        for kp, kd, m, clean in rows:
            print(f"  {kp:<5g} {kd:<5g} {m['hold_mean'] / a.target * 100:4.0f}%  {m['hold_mean']:5.2f}  {m['hold_wob']:5.2f}   {m['idle_sd']:5.2f}  "
                  f"{m['ring']:4.2f}  {m['vane_hf']:5.2f}   {m['sat'] * 100:4.0f}%   {'clean' if clean else 'NOT clean ' + str(m.get('flag') or '')}")
        good = [r for r in rows if r[3]]
        if good:
            kp, kd, m, _ = max(good, key=lambda r: r[2]["hold_mean"])
            print(f"\n  best clean run: P {kp:g} / D {kd:g}, holds {m['hold_mean']:.2f} deg ({m['hold_mean'] / a.target * 100:.0f} % of the target)")
            self.gains[axis] = dict(kp=kp, kd=kd, edge_hold=hold)
        else:
            print("\n  no run was clean under the limits (shake <= %.2f, ring <= %.2f, wobble <= %.2f)" % (CALM["shake"], CALM["ring"], CALM["hold_sd"]))
        return rows

    def zhover(self, seconds, stop_mm, xg, yg):
        """Hold a height with the ToF controller (firmware `thold`) while the attitude loop keeps the stand upright,
        and report how well it reached and kept the height. The target sits below the stand's hard stop."""
        a, rig, lk = self.args, self.rig, self.rig.link
        tgt = a.ztarget or max(40.0, stop_mm - 100.0)
        ceil = max(100.0, stop_mm - 10.0)
        if tgt < 30 or tgt > ceil - 50:
            raise at.LinkError(f"a {tgt:g} mm target does not fit below a stop at {stop_mm:g} mm (ceiling {ceil:g} mm)")
        self.battery_break()
        print(f"\n== Height hold for {seconds:g} s: target {tgt:g} mm, stop at {stop_mm:g} mm, throttle clamp {a.zmax_us:g} us; "
              f"X gains P {xg[0]:g} D {xg[1]:g}, Y gains P {yg[0]:g} D {yg[1]:g}")
        rig.stab_off()
        for k, v in (("tkpx", xg[0]), ("tkdx", xg[1]), ("tkpy", yg[0]), ("tkdy", yg[1]), ("tkox", 0), ("tkoy", 0)):
            lk.cmd(f"cfg {k} {v:g}", rf"^# TPAR {k} {round(v * 1e6)}\b")
        lk.cmd(f"cfg sglpf {a.lpf:g}", rf"gyro \w+ lpf {round(a.lpf)} Hz")
        for k, v in (("thtgt", tgt), ("thceil", ceil), ("thtime", seconds + 25), ("thmax", a.zmax_us)):
            lk.cmd(f"cfg {k} {v:g}", r"^# THOLD kp", 3.0)
        st = lk.cmd("tof", r"^# TOF1 (ok|MISSING)", 3.0)
        lk.cmd("tof zero both", r"^# TOF\d (zeroing|absent)", 3.0)
        rig.sleep(1.8)
        hz = lk.cmd("tof", r"height (-?\d+) mm", 3.0)
        h0 = int(re.search(r"height (-?\d+) mm", hz).group(1))
        if "MISSING" in st and "TOF2 ok" not in "".join(lk.events_since(lk.mark() - 4)) and not rig.sim:
            print("  note: ToF sensor 1 is missing; the hold needs at least one working sensor")
        if abs(h0) > 40 and not rig.sim:
            raise at.LinkError(f"the ToF reads {h0} mm on the ground after zeroing: it must read about 0 (stand resting on its feet)")
        lk.cmd("torque physics", r"^# TCFG ")
        lk.cmd("torque live", r"^# TCFG \d 0 ")
        lk.cmd("stab on", r"^# STAB ON")
        lk.cmd("stab level zero", r"^# STAB level trim", 3.0)
        lk.cmd("on", r"^# (ON |already ON)", 3.0)
        rig.sleep(a.arm_wait)
        lk.clear_telemetry()
        mark = lk.mark()
        lk.cmd(f"thold {tgt:g}", r"^# THOLD START", 3.0)
        t0, hold_t, landing, why, land_t = time.monotonic(), None, False, "", 0.0
        limit = 0.6 if rig.sim else seconds + 45
        while time.monotonic() - t0 < limit:
            if not lk.alive:
                raise at.LinkError("link lost during the height hold")
            with lk.lock:
                hrows, last = list(lk.h[-3:]), (lk.a[-1] if lk.a else None)
            if hold_t is None and any(r[1] == "HOLD" for r in hrows):
                hold_t = time.monotonic()
            if last and (abs(last[3]) > 12 or abs(last[1]) > 12):
                why = f"tilt {last[3]:.1f}/{last[1]:.1f} deg passed 12"
                break
            if hold_t and not landing and time.monotonic() - hold_t > seconds:
                lk.send("land")
                landing, land_t = True, time.monotonic()
            if landing and lk.state in ("IDLE", "OFF"):
                break
            if landing and time.monotonic() - land_t > 5.0:
                print("  the firmware's landing did not finish in 5 s (the ToF reads above its landing threshold on the stand's feet): cutting the motor")
                break
            time.sleep(0.05)
        with lk.lock:
            H, A, B = list(lk.h), list(lk.a), list(lk.b)
        ev = lk.events_since(mark)                       # before our own stop, which would show up as an abort
        rig.safe_stop()
        if any("stand link LOST" in t for t in ev):
            print("  the radio link dropped during the hold: not judged, run it again")
            return None
        aborts = [t for t in ev if "THOLD ABORT" in t or "# ABORT" in t]
        lift = next((t for t in ev if "lift-off" in t), "")
        holdrows = [r for r in H if r[1] == "HOLD"]
        if len(holdrows) < 25:
            print("  no height hold was reached: " + (aborts[0] if aborts else (lift or "no lift-off")))
            self.gate("height hold", "FAIL", aborts[0] if aborts else "no lift-off")
            return False
        import statistics as sts
        t_lift = holdrows[0][0]
        reach = next((r for r in holdrows if r[3] >= tgt - 20), None)
        t_reach = reach[0] if reach else None
        post = [r for r in holdrows if t_reach is not None and r[0] >= t_reach]
        overshoot = max((r[3] for r in post), default=0) - tgt
        end = max(r[0] for r in holdrows if r[1] == "HOLD")
        win = [r for r in holdrows if t_reach is not None and t_reach + 3 <= r[0] <= end]
        out = os.path.join(self.out, "zhover_trace.csv")
        with open(out, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "phase", "target_mm", "height_mm", "speed_mm_s", "throttle_us", "hover_us"])
            for r in H:
                w.writerow([round(r[0] - H[0][0], 3)] + list(r[1:]))
        print(f"\n  {len(H)} height rows (saved {out})")
        if lift:
            print("  " + lift.lstrip("# "))
        if t_reach is None:
            print(f"  never reached {tgt:g} mm (highest {max(r[3] for r in holdrows)} mm)")
            self.gate("height hold", "FAIL", "never reached the target")
            return False
        print(f"  reached {tgt:g} mm (within 20) {t_reach - t_lift:.1f} s after lift-off; first-climb overshoot {overshoot:+.0f} mm")
        ok = bool(win) and not why and not aborts
        if win:
            hs = [r[3] for r in win]
            err = [h - tgt for h in hs]
            mean, sd = sts.mean(err), sts.pstdev(err)
            touch = max(hs) >= stop_mm - 15
            thr = [r[5] for r in win]
            ta = [x for x in A if win[0][0] <= x[0] <= win[-1][0]]
            tw = max((max(abs(x[3]), abs(x[1])) for x in ta), default=0)
            tsd = max((sts.pstdev([x[3] for x in ta]), sts.pstdev([x[1] for x in ta])), default=0) if len(ta) > 5 else 0
            vs = [r[4] for r in win]
            print(f"  settled {len(win)} rows over {win[-1][0] - win[0][0]:.1f} s: height error mean {mean:+.1f} mm  sd {sd:.1f}  "
                  f"range {min(hs) - tgt:+.0f}..{max(hs) - tgt:+.0f} mm  vertical speed sd {sts.pstdev(vs):.0f} mm/s")
            print(f"  throttle mean {sts.mean(thr):.0f} us  sd {sts.pstdev(thr):.0f}   tilt worst {tw:.1f} deg  sd {tsd:.2f} deg")
            if B:
                pk = [b[4] for b in B if win[0][0] <= b[0] <= win[-1][0]]
                if pk:
                    print(f"  thrust model {sts.mean(pk):.1f} N mean")
            ok = ok and abs(mean) <= 15 and sd <= 12 and overshoot <= 60 and tw <= 3.0 and not touch
            if touch:
                print(f"  the height reached the stop ({stop_mm:g} mm): the target is too high for a free hold")
            self.zstats = dict(mean=mean, sd=sd, overshoot=overshoot)
        if why:
            print(f"  ABORTED: {why}")
        self.gate(f"height hold {seconds:g} s at {tgt:g} mm", "PASS" if ok else "FAIL",
                  "mean error <= 15 mm, sd <= 12 mm, overshoot <= 60 mm, tilt <= 3 deg" if ok else (why or "see the numbers above"))
        return ok

    def hover(self, seconds, xg, yg):
        """Hold the stand upright (target 0) with the fan on for `seconds`, on both axes, and report how still it stayed."""
        a, rig, lk = self.args, self.rig, self.rig.link
        hold = a.holds[0]
        self.battery_break()
        print(f"\n== Hover at 0 deg for {seconds:g} s: Hold {hold:g} %, X gains P {xg[0]:g} D {xg[1]:g}, Y gains P {yg[0]:g} D {yg[1]:g}, filter {a.lpf:g} Hz")
        if xg != yg:
            print("  note: the Y gains have not been tuned on this rig" if yg == (1.0, 0.5) else "")
        rig.stab_off()
        for k, v in (("tkpx", xg[0]), ("tkdx", xg[1]), ("tkpy", yg[0]), ("tkdy", yg[1])):
            lk.cmd(f"cfg {k} {v:g}", rf"^# TPAR {k} {round(v * 1e6)}\b")
        lk.cmd(f"cfg sglpf {a.lpf:g}", rf"gyro \w+ lpf {round(a.lpf)} Hz")
        for k, v in (("tkox", a.hover_ox), ("tkoy", a.hover_oy)):
            lk.cmd(f"cfg {k} {v:g}", rf"^# TPAR {k} {round(v * 1e6)}\b")
        lk.cmd("torque physics", r"^# TCFG ")
        lk.cmd("torque live", r"^# TCFG \d 0 ")
        lk.cmd("stab on", r"^# STAB ON")
        lk.cmd("stab level zero" if a.hover_abs else "stab level", r"^# STAB level trim", 3.0)
        lk.cmd("on", r"^# (ON |already ON)", 3.0)
        rig.sleep(a.arm_wait)
        idx = lk.mark()
        lk.send("hold 5")                                  # motor at zero throttle first, then ramp: a step to a high throttle can drop the radio
        end = time.monotonic() + 4
        while lk.state not in ("HOLD", "3") and time.monotonic() < end:
            time.sleep(0.05)
        if lk.state not in ("HOLD", "3"):
            rig.safe_stop()
            raise at.LinkError("Hold did not start")
        level = 5.0
        while level < hold - 1e-6:
            level = min(hold, level + 0.25)                # 0.25 of duty = 5 of throttle (in percent)
            lk.send(f"hold {level:g}")
            rig.sleep(0.25)
        rig.sleep(a.settle)
        lk.cmd("stab level zero" if a.hover_abs else "stab level", r"^# (STAB level trim|ERR)", 3.0)
        rig.sleep(0.8)
        lk.clear_telemetry()
        mark = lk.mark()
        t_start, aborted = time.monotonic(), ""
        while time.monotonic() - t_start < (seconds if not rig.sim else 0.3):
            if not lk.alive:
                raise at.LinkError("link lost during the hover")
            with lk.lock:
                last = lk.a[-1] if lk.a else None
            lim = min(a.abort_lean, 12.0)                    # a hover that leaves +/-12 deg is a failure; cut the motor
            if last and (abs(last[3]) > lim or abs(last[1]) > lim):
                aborted = f"tilt {last[3]:.1f}/{last[1]:.1f} deg passed {lim:g}"
                break
            time.sleep(0.05)
        with lk.lock:
            rows = list(lk.a)
            vrows = list(lk.b)
        rig.safe_stop()
        for k in ("tkox", "tkoy"):                       # the offset is for this test only: leanchecks must not inherit it
            try:
                lk.cmd(f"cfg {k} 0", rf"^# TPAR {k} 0\b")
            except at.LinkError:
                print(f"  warning: could not reset {k} to 0; it clears when the MKR resets")
        ev = lk.events_since(mark)
        trim = next((t for t in ev if "level trim" in t), "")
        if any("stand link LOST" in t for t in ev):
            print("  the radio link dropped during the hover: not judged, run it again")
            return None
        if len(rows) < 20:
            print("  no telemetry came back; nothing to judge")
            return None
        import statistics as st
        out = os.path.join(self.out, "hover_trace.csv")
        with open(out, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "tilt_x_deg", "tilt_y_deg"])
            t0 = rows[0][0]
            for r in rows:
                w.writerow([round(r[0] - t0, 3), r[3], r[1]])
        print(f"\n  {len(rows)} samples over {rows[-1][0] - rows[0][0]:.1f} s (saved {out})")
        verdicts, stats = [], {}
        for name, i in (("X (V2/V4 axis)", 3), ("Y (V1/V3 axis)", 1)):
            v = [r[i] for r in rows]
            mean, sd, mx = st.mean(v), st.pstdev(v), max(abs(x) for x in v)
            outside = sum(abs(x) > 2.0 for x in v) / len(v) * 100
            ok = mx <= 1.5 and sd <= 0.4
            stats[name[0]] = dict(sd=sd, worst=mx, ptp=max(v) - min(v))
            verdicts.append(ok)
            print(f"  {name}: mean {mean:+.2f}  sd {sd:.2f}  peak-to-peak {max(v) - min(v):.1f}  worst {mx:.1f} deg  outside +/-2 deg {outside:.0f} %  -> {'PASS' if ok else 'FAIL'}")
        if vrows:
            worst = max(max(abs(b[1]), abs(b[2])) for b in vrows)
            print(f"  largest vane angle used (V2/V4 pair): {worst:.1f} deg")
        if trim:
            print(f"  {trim.lstrip('# ')}  (the offset of the level pose from the IMU's vertical)")
        if aborted:
            print(f"  ABORTED: {aborted}")
        ok = all(verdicts) and not aborted
        self.last_hover = stats
        self.gate(f"hover {seconds:g} s at 0 deg", "PASS" if ok else "FAIL", "within 1.5 deg and sd <= 0.4 on both axes" if ok else (aborted or "see the numbers above"))
        return ok

    def judge(self, row):
        """You watch the stand and decide. The script gives no verdict here, only the numbers."""
        while True:
            got = input("    what did you see?  [c] calm / smooth   [b] barely oscillating   [o] oscillating a lot   [q] stop > ").strip().lower()[:1]
            if got in ("c", "b", "o", "q"):
                return got

    def guided_axis(self, axis):
        """Your method, repeated: P up (D low) until it barely oscillates, D up until it smooths, then P up again."""
        a = self.args
        hold = a.holds[0]
        print(f"\n== 4. Guided tuning: {AXES[axis][1]} at Hold {hold:g} %")
        print("  Round 1: D stays small while P goes up. Say b when it BARELY oscillates (o = wild: P steps back).")
        print("  Then P freezes and D goes up until you say c (smooth). Then you can push P higher with that D and repeat.")
        print("  Numbers to look at each run: shake-before (shaking before the lean), wobble (shaking while held), ring (after the return).")
        d_floor, kp_start, result, rnd = a.p_phase_d, 2.0, None, 0
        while True:
            rnd += 1
            lo, hi, kp, tries, barely = None, None, kp_start, 0, None
            print(f"\n  -- round {rnd}: raising P with D {d_floor:g}")
            while barely is None and tries < 14:
                tries += 1
                m, row = self.run(f"guided P r{rnd}", axis, hold, kp, d_floor)
                j = self.judge(row)
                if j == "q":
                    return self._finish_guided(axis, hold, result)
                if j == "b":
                    barely = kp
                elif j == "c":
                    lo = kp
                    kp = round(kp * 1.25, 2) if hi is None else round((kp + hi) / 2, 2)
                else:
                    hi = kp
                    kp = round(hi * 0.8, 2) if lo is None else round((lo + hi) / 2, 2)
                if barely is None and lo is not None and hi is not None and hi - lo < 0.4:
                    barely = hi
                    print(f"  P {lo:g} was fine and P {hi:g} was wild: taking P {hi:g} as the barely-oscillating point")
                if kp > 20:
                    self.notes.append(f"{axis.upper()}: no oscillation up to P 20")
                    return self._finish_guided(axis, hold, result)
            if barely is None:
                print("  no barely-oscillating point found")
                break
            print(f"\n  P {barely:g} barely oscillates with D {d_floor:g}. Now D goes up with P frozen.")
            kd, prev, best_kd = max(0.1, round(d_floor * 1.4, 3)), d_floor, None
            for step in range(9):
                m, row = self.run(f"guided D r{rnd}", axis, hold, barely, kd)
                j = self.judge(row)
                if j == "q":
                    return self._finish_guided(axis, hold, result)
                if j == "c":
                    best_kd = kd
                    break
                if j == "o" and step > 0:
                    print(f"  more D made it worse: going back to D {prev:g}")
                    best_kd = prev
                    break
                prev, kd = kd, round(kd * 1.4, 3)
            if best_kd is None:
                self.notes.append(f"{axis.upper()}: still oscillating at P {barely:g}, D {prev:g}")
                break
            result = (barely, best_kd)
            print(f"  round {rnd}: P {barely:g} with D {best_kd:g} is smooth.")
            if not yes("push P higher with this D and go another round"):
                break
            d_floor, kp_start = best_kd, round(barely * 1.25, 2)
        return self._finish_guided(axis, hold, result)

    def _finish_guided(self, axis, hold, result):
        if not result:
            self.gate(f"{axis.upper()} gains chosen with you", "FAIL", "no smooth setting reached")
            return None
        barely, best_kd = result
        back = float(ask("back P off by what percent for margin", 10)) / 100.0
        kp_final = round(barely * (1 - back), 2)
        self.gains[axis] = dict(kp=kp_final, kd=best_kd, barely_P=barely, smooth_D=best_kd, edge_hold=hold)
        self.gate(f"{axis.upper()} gains chosen with you", "PASS", f"barely P {barely:g}, smooth D {best_kd:g}; using P {kp_final:g}, D {best_kd:g}")
        return kp_final, best_kd

    def verify_axis(self, axis):
        a = self.args
        kp, kd = self.gains[axis]["kp"], self.gains[axis]["kd"]
        print(f"\n== 5. Verify {axis.upper()} at P {kp}, D {kd}")
        allok, worst_reach = True, 1.0
        for hold in a.holds:
            runs = [self.run("verify", axis, hold, kp, kd) for _ in range(2)]
            held = [r[0]["hold_mean"] for r in runs if r[0].get("hold_mean") is not None]
            repeat = (abs(held[0] - held[1]) <= 0.7) if len(held) == 2 else False
            ok = all(r[1]["calm"] for r in runs) and repeat
            allok &= ok
            for h in held:
                worst_reach = min(worst_reach, h / a.target)
            print(f"  Hold {hold:g} %: {'PASS' if ok else 'FAIL'}  held {held}  (repeat within 0.7: {repeat})")
        self.gate(f"{axis.upper()} verified at every thrust", "PASS" if allok else "FAIL", f"lowest held/target {worst_reach:.2f}")
        if a.rig == "free":
            self.gate(f"{axis.upper()} reaches the commanded lean (no spring)", "PASS" if worst_reach >= 0.9 else "FAIL",
                      f"held/target {worst_reach:.2f} (want >= 0.90)")
        else:
            self.notes.append(f"{axis.upper()} held/target {worst_reach:.2f} on the sprung stand: expected to be below 1 (the spring); "
                              "rerun with --rig free to check the real tracking")

    def report(self):
        a = self.args
        lines = [f"# AirX commissioning report", "",
                 f"Run {dt.datetime.now():%Y-%m-%d %H:%M}, rig: {a.rig}, Hold {', '.join(f'{h:g}' for h in a.holds)} %, "
                 f"lean {a.target:g} deg, gyro filter {a.lpf:g} Hz, {self.spins} spin-ups.", "", "## Gates", ""]
        for name, status, detail in self.gates:
            lines.append(f"- **{status}** {name}" + (f": {detail}" if detail else ""))
        lines += ["", "## Gains to use", ""]
        if "x" in self.gains:
            lines += [f"- X axis: `cfg tkpx {self.gains['x']['kp']:g}`, `cfg tkdx {self.gains['x']['kd']:g}`"]
        if "y" in self.gains:
            lines += [f"- Y axis: `cfg tkpy {self.gains['y']['kp']:g}`, `cfg tkdy {self.gains['y']['kd']:g}`"]
        lines += [f"- `cfg sglpf {a.lpf:g}`", "", "To make them the firmware defaults: "
                  "`python3 tools/apply_gains.py <this folder>/gains.json`, then rebuild and flash.", ""]
        if self.thrust_rows:
            lines += ["## Thrust", ""] + [f"- Hold {r['hold']:g} %: model {r['model_N']} N, measured {r['measured_N']} N, ratio {r['ratio']}"
                                          for r in self.thrust_rows] + [""]
        if self.notes:
            lines += ["## Notes", ""] + [f"- {n}" for n in self.notes] + [""]
        lines += ["## NOT checked by this run (each one can stop a flight)", "",
                  "- Thrust-to-weight: the vehicle's mass and its thrust on your 6S pack at full throttle.",
                  "- Yaw / roll damping (`tkdz`): never excited.",
                  "- Failsafe: today a lost link stops the motor, which in flight means falling. Decide the behaviour first.",
                  "- Radio range: the ground station is Wi-Fi; check it outdoors with the motor off.",
                  "- Altitude sensing outdoors: the VL53L0X time-of-flight sensors fail in sunlight.",
                  "- Low-voltage cutoff: the firmware has the limit but no command to set it.",
                  "- Steady offsets: with no integral, a center-of-mass or thrust-line offset leaves a constant tilt.",
                  "- Free-flight dynamics: run this again with `--rig free` and then on a tether.", ""]
        with open(os.path.join(self.out, "report.md"), "w") as f:
            f.write("\n".join(lines))
        with open(os.path.join(self.out, "gains.json"), "w") as f:
            json.dump(dict(rig=a.rig, lpf=a.lpf, holds=a.holds, **self.gains), f, indent=2)
        print("\n" + "\n".join(lines))
        print(f"\nsaved to {self.out}/ (report.md, gains.json, results.csv)")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?", default=S.PORT)
    ap.add_argument("--rig", choices=("spring", "free"), default="spring")
    ap.add_argument("--holds", default="7.25,8,9", help="thrust points, Hold %%, comma separated")
    ap.add_argument("--p-phase-d", type=float, default=0.05, help="guided mode: D while P is being raised (0 = none)")
    ap.add_argument("--start-p", type=float, default=0.0, help="skip edge-search steps below this P")
    ap.add_argument("--hover", type=float, help="hold upright (0 deg) with the fan on for this many seconds and report how still it stayed")
    ap.add_argument("--zhover", type=float, help="hold a height with the ToF controller for this many seconds (needs --zstop)")
    ap.add_argument("--zstop", type=float, default=300.0, help="height of the stand's hard stop in mm above the ToF zero")
    ap.add_argument("--ztarget", type=float, default=0.0, help="height target in mm (default: 100 mm below the stop)")
    ap.add_argument("--zmax-us", type=float, default=1850.0, help="highest throttle the height hold may use, us")
    ap.add_argument("--hover-sweep", help="run the hover once per P/D pair and rank them by how still the stand stayed, e.g. 'p5 d0.5, p4 d0.4'")
    ap.add_argument("--hover-relative", dest="hover_abs", action="store_false", help="hover about the pose the stand levels to; the default is absolute 0 (true vertical from the gravity vector)")
    ap.add_argument("--hover-ox", type=float, default=0.0, help="constant X torque offset for the hover, N.m toward +tilt (stand only)")
    ap.add_argument("--hover-oy", type=float, default=0.0, help="constant Y torque offset for the hover, N.m (stand only)")
    ap.add_argument("--hover-x", help="X gains for the hover, e.g. 'p6.75 d0.585'")
    ap.add_argument("--hover-y", help="Y gains for the hover (default: the same as X; Y has not been tuned)")
    ap.add_argument("--sweep", help="run these P/D pairs once each and rank them, e.g. 'p8 d0.9, p10 d1.1'")
    ap.add_argument("--guided", action="store_true", help="you judge each run (calm / barely oscillating / wild) and it follows your P-then-D method")
    ap.add_argument("--quick", action="store_true", help="only the first Hold")
    ap.add_argument("--axes", default="x,y")
    ap.add_argument("--target", type=float, default=S.TARGET)
    ap.add_argument("--lpf", type=float, default=20.0)
    ap.add_argument("--dratio", type=float, default=0.085, help="starting D/P ratio (0.0867 was calm on the stand); D is raised from here when a run is not calm")
    ap.add_argument("--rest", type=float, default=60.0)
    ap.add_argument("--cells", type=int, default=6)
    ap.add_argument("--min-cell", type=float, default=3.7, help="pause for a battery swap below this V/cell")
    ap.add_argument("--battery-every", type=int, default=10, help="without a pack sensor, ask for a battery check this often")
    ap.add_argument("--vlim", type=float, default=40.0)
    ap.add_argument("--vanehz", type=int)
    ap.add_argument("--arm-wait", type=float, default=3.5)
    ap.add_argument("--settle", type=float, default=2.0)
    ap.add_argument("--abort-lean", type=float, default=25.0)
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--out")
    args = ap.parse_args()
    args.holds = [float(h) for h in args.holds.split(",")][:1 if args.quick else None]
    args.axes = [x for x in args.axes.split(",") if x in AXES]
    # fields the shared Rig/trial code reads
    args.direction, args.hold = "v4", args.holds[0]
    args.no_level, args.cooldown = False, 0.0
    args.max_kp, args.max_kd, args.lpf_min, args.lpf_max = 20.0, 5.0, 2.0, 25.0
    args.start_kp = args.start_kd = None

    outdir = args.out or "commission_" + dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    os.makedirs(outdir, exist_ok=True)
    raw = os.path.join(outdir, "raw.log")
    try:
        link = at.SimLink(args.port, raw) if args.sim else at.Link(args.port, raw)
    except (OSError, at.LinkError) as e:
        sys.exit(f"cannot connect to {args.port}: {e}")
    rig = at.Rig(link, args)
    com = Commission(rig, args, outdir)

    spins = len(args.axes) * (5 + len(args.holds) * 2)
    print(f"""
COMMISSIONING   rig: {args.rig}   Hold {', '.join(f'{h:g}' for h in args.holds)} %   axes {', '.join(a.upper() for a in args.axes)}
  roughly {spins} spin-ups, about {spins * (20 + args.rest) / 60:.0f} minutes plus battery swaps.
  * stand strapped down, upright, free to lean; fan not spinning yet; hand on the motor power kill the whole time
  * keep the ground station (host/ground_station.py) closed""")
    if not args.sim and input("Type GO to start: ").strip().upper() != "GO":
        link.close()
        return
    try:
        com.preflight()
        if args.zhover:
            def zpair(txt, default):
                m = re.search(r"p\s*([\d.]+)\s*d\s*([\d.]+)", (txt or "").lower())
                return (float(m.group(1)), float(m.group(2))) if m else default
            xg = zpair(args.hover_x, (4.0, 0.6))
            yg = zpair(args.hover_y, xg)
            for attempt in range(1, 3):
                try:
                    res = com.zhover(args.zhover, args.zstop, xg, yg)
                except at.LinkError as e:
                    print(f"  attempt {attempt}: {e}")
                    res = None
                    rig.safe_stop()
                if res is not None:
                    break
                if attempt < 2:
                    print("  the radio link dropped; resting 25 s and trying once more")
                    time.sleep(25)
            return
        if args.hover_sweep:
            pairs = [(float(a), float(b)) for a, b in re.findall(r"p\s*([\d.]+)\s*d\s*([\d.]+)", args.hover_sweep.lower())]
            secs = args.hover or 10.0
            table = []
            for k, (kp, kd) in enumerate(pairs):
                com.last_hover = None
                com.hover(secs, (kp, kd), (kp, kd))
                if com.last_hover:
                    table.append((kp, kd, com.last_hover))
                if k < len(pairs) - 1:
                    com.rest()
            print("\n  hover sweep (X = V2/V4 axis, Y = V1/V3 axis; both use the same P/D here)")
            print("  P      D      X sd   X worst   Y sd   Y worst")
            for kp, kd, st_ in sorted(table, key=lambda r: r[2]["X"]["sd"] + r[2]["Y"]["sd"]):
                print(f"  {kp:<5g} {kd:<6g} {st_['X']['sd']:5.2f}  {st_['X']['worst']:6.2f}   {st_['Y']['sd']:5.2f}  {st_['Y']['worst']:6.2f}")
            return
        if args.hover:
            def pair(txt, default):
                m = re.search(r"p\s*([\d.]+)\s*d\s*([\d.]+)", (txt or "").lower())
                return (float(m.group(1)), float(m.group(2))) if m else default
            xg = pair(args.hover_x, (6.75, 0.585))
            yg = pair(args.hover_y, xg)
            for attempt in range(1, 4):                      # the radio can drop when the motor starts: repeat, up to 3 times
                try:
                    res = com.hover(args.hover, xg, yg)
                except at.LinkError as e:
                    print(f"  attempt {attempt}: {e}")
                    res = None
                    rig.safe_stop()
                if res is not None:
                    break
                if attempt < 3:
                    print(f"  attempt {attempt} lost the radio link; resting 25 s and trying again")
                    time.sleep(25)
                    try:
                        rig.zero_gyro()
                    except at.LinkError as e:
                        print(f"  {e}")
                        break
            return
        if args.sweep:
            pairs = [(float(a), float(b)) for a, b in re.findall(r"p\s*([\d.]+)\s*d\s*([\d.]+)", args.sweep.lower())]
            if not pairs:
                raise at.LinkError("--sweep needs pairs like 'p8 d0.9, p10 d1.1'")
            if (getattr(link, 'pack_mv', None) or 0) > 15000:
                com.pack_ok = True                       # the divider reads; use it for the battery pauses
            com.sweep(pairs, args.axes[0])
            return
        com.pack_stage()
        com.thrust_stage()
        for axis in args.axes:
            if (com.guided_axis(axis) if args.guided else com.tune_axis(axis)):
                com.verify_axis(axis)
    except (KeyboardInterrupt, EOFError):
        print("\nstopping")
        rig.safe_stop()
    except at.LinkError as e:
        print(f"\nERROR: {e}")
        rig.safe_stop()
        com.gate("run completed", "FAIL", str(e))
    finally:
        com.report()
        link.close()


if __name__ == "__main__":
    main()
