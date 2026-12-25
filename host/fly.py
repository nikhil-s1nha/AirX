#!/usr/bin/env python3
"""Fly the vehicle from the laptop: attitude is stabilised on board, you set the throttle.

  python3 host/fly.py [PORT]            (default port: the ground XIAO)

What protects the flight (all in the MKR firmware, so they work when the laptop or the radio does not):
  * link silent 1.5 s          -> controlled descent: throttle ramps down, the attitude loop keeps running, motor off at the end
  * pack < 21.8 V for 1.5 s    -> the same controlled descent;   pack < 20.4 V for 0.5 s -> motor cut
  * tilt past stilt (40 deg)   -> motor cut
  * throttle is capped (--cap) and rate-limited
  * x or SPACE                 -> immediate motor cut (stop + off), repeated
Keys:  w/s throttle +/-1 %   W/S +/-5 %   0 throttle to zero   h remember this as hover   g go to the remembered hover
       l controlled landing   x or SPACE KILL   q land and quit
"""
import argparse
import os
import re
import select
import sys
import termios
import time
import tty
import types

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import auto_tune as at  # noqa: E402

try:
    import tune_settings
    DEFAULT_PORT = tune_settings.PORT
except Exception:  # noqa: BLE001
    DEFAULT_PORT = "/dev/cu.usbmodem1201"


class Keys:
    """Single keypresses from the terminal, or a scripted string (--keys) for tests."""

    def __init__(self, script=None):
        self.script, self.fd, self.old = list(script) if script else None, None, None
        if self.script is None and sys.stdin.isatty():
            self.fd = sys.stdin.fileno()
            self.old = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)

    def get(self, timeout):
        if self.script is not None:
            time.sleep(timeout)
            return self.script.pop(0) if self.script else ""
        if self.fd is None:
            time.sleep(timeout)
            return ""
        r, _, _ = select.select([sys.stdin], [], [], timeout)
        return sys.stdin.read(1) if r else ""

    def close(self):
        if self.fd is not None:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?", default=DEFAULT_PORT)
    ap.add_argument("--cap", type=float, default=60.0, help="highest throttle in %% the tool will command (default 60)")
    ap.add_argument("--kp", type=float, default=4.0)
    ap.add_argument("--kd", type=float, default=0.6)
    ap.add_argument("--lpf", type=float, default=20.0, help="gyro filter, Hz")
    ap.add_argument("--slew", type=int, default=150, help="throttle rate, us per second (10 us = 1 %%)")
    ap.add_argument("--fs-rate", type=int, default=120, help="controlled-descent throttle drop, us per second")
    ap.add_argument("--fs-hb", type=int, default=1500, help="ms of link silence before the descent")
    ap.add_argument("--lv-descent", type=float, default=21.8, help="pack V: below this for 1.5 s -> descent")
    ap.add_argument("--lv-cut", type=float, default=20.4, help="pack V: below this for 0.5 s -> motor cut")
    ap.add_argument("--lv-warn", type=float, default=22.2)
    ap.add_argument("--min-pack", type=float, default=23.0, help="refuse to start below this pack voltage")
    ap.add_argument("--hover", type=float, default=None, help="remembered hover throttle in %% (h/g keys set it live)")
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--keys", help="scripted keys (tests)")
    args = ap.parse_args()
    cap_us = int(round(1000 + min(args.cap, 100.0) * 10))

    lk = at.SimLink(args.port, None) if args.sim else at.Link(args.port, None)
    rig = at.Rig(lk, types.SimpleNamespace(vlim=40.0, vanehz=0))
    keys = None
    started = False
    try:
        print("== Preflight")
        t_end = time.monotonic() + (0.3 if args.sim else 8)
        while time.monotonic() < t_end:
            time.sleep(0.05)
        if not lk.state or time.monotonic() - lk.last_rx > 2.0:
            raise at.LinkError("no live telemetry from the vehicle: power-cycle the MKR, wait 20 s, keep other devices off EDF-STAND")
        rig.stab_off()
        lk.send("cfg vsense 1")
        time.sleep(0.6)
        pack = (lk.pack_mv or 0) / 1000.0
        print(f"  pack reads {pack:.2f} V")
        if not args.sim and pack < args.min_pack:
            raise at.LinkError(f"pack {pack:.2f} V is below the {args.min_pack:.1f} V start limit (or the divider is not read): "
                               "swap/charge the pack, or check A3. Nothing was started")
        rig.zero_gyro()
        rig.set_vane_limits(types.SimpleNamespace(vlim=40.0, vanehz=0))
        for k, v in (("tkpx", args.kp), ("tkdx", args.kd), ("tkpy", args.kp), ("tkdy", args.kd), ("tkox", 0), ("tkoy", 0), ("tkffx", 0), ("tkffy", 0)):
            lk.cmd(f"cfg {k} {v:g}", rf"^# TPAR {k} {round(v * 1e6)}\b")
        lk.cmd(f"cfg sglpf {args.lpf:g}", rf"gyro \w+ lpf {round(args.lpf)} Hz")
        for line in (f"cfg thrcap {cap_us}", f"cfg thrslew {args.slew}", f"cfg fsrate {args.fs_rate}", f"cfg fshb {args.fs_hb}",
                     f"cfg lvd {round(args.lv_descent * 1000)}", f"cfg lvc {round(args.lv_cut * 1000)}", f"cfg lvw {round(args.lv_warn * 1000)}"):
            idx = lk.mark()
            lk.send(line)
            time.sleep(0.3 if not args.sim else 0.01)
            err = [t for t in lk.events_since(idx) if t.startswith("# ERR")]
            if err:
                raise at.LinkError(f"{line}: {err[0]}")
        print(f"  gains P {args.kp:g} D {args.kd:g}, gyro {args.lpf:g} Hz, throttle cap {args.cap:g} %, slew {args.slew / 10:g} %/s")
        print(f"  failsafes: link silent {args.fs_hb / 1000:g} s or pack < {args.lv_descent:g} V -> controlled descent "
              f"({args.fs_rate / 10:g} %/s); pack < {args.lv_cut:g} V or tilt > 40 deg -> motor cut")
        print("\n  Before you type FLY:")
        print("   * the vehicle is held UPRIGHT and still (the level reference is set from its pose: true vertical)")
        print("   * area clear, nobody near the fan, your hand on the motor power kill, tether/lines attached for the first tests")
        print("   * the laptop stays on the ground XIAO link; keep the radio in line of sight")
        if input("  Type FLY to start: ").strip() != "FLY":
            print("  cancelled")
            return 1
        lk.cmd("torque physics", r"^# TCFG ")
        lk.cmd("torque live", r"^# TCFG \d 0 ")
        lk.cmd("stab on", r"^# STAB ON")
        lk.cmd("stab level zero", r"^# STAB level trim", 3.0)
        lk.cmd("on", r"^# (ON |already ON)", 3.0)
        started = True
        time.sleep(0.05 if args.sim else 3.5)
        lk.send("hold 5")
        end = time.monotonic() + 4
        while lk.state not in ("HOLD", "3") and time.monotonic() < end:
            time.sleep(0.05)
        if lk.state not in ("HOLD", "3") and not args.sim:
            raise at.LinkError("the motor controller did not enter HOLD")
        lk.cmd("fly on", r"^# FLY ON", 3.0)
        print("\n  AIRBORNE CONTROL: w/s throttle, l land, x KILL, q land+quit.  (throttle is 0 now)\n")
        keys = Keys(args.keys)
        target = 0.0
        hover = args.hover
        last_status = 0.0
        landing = False
        mark = lk.mark()
        while True:
            k = keys.get(0.1)
            if k in ("x", " "):
                print("\n  KILL")
                for _ in range(3):
                    rig.safe_stop()
                started = False
                return 0
            if k in ("w", "s", "W", "S", "0", "g") and not landing:
                if k == "w": target += 1
                elif k == "s": target -= 1
                elif k == "W": target += 5
                elif k == "S": target -= 5
                elif k == "0": target = 0
                elif k == "g" and hover is not None: target = hover
                target = max(0.0, min(args.cap, target))
                lk.send(f"thr {target:g}")
            elif k == "h":
                if lk.thr_us:
                    hover = (lk.thr_us - 1000) / 10.0
                    print(f"\n  hover remembered: {hover:.1f} %")
            elif k == "l" or k == "q":
                landing = True
                lk.send("fly land")
                if k == "q":
                    break
            now = time.monotonic()
            if now - last_status > 0.2:
                last_status = now
                with lk.lock:
                    row = lk.a[-1] if lk.a else None
                tx = f"{row[3]:+5.1f}" if row else "  n/a"
                ty = f"{row[1]:+5.1f}" if row else "  n/a"
                thr = (lk.thr_us - 1000) / 10.0 if lk.thr_us else 0.0
                age = now - lk.last_rx
                v = (lk.pack_mv or 0) / 1000.0
                ev = lk.events_since(mark)
                mark = lk.mark()
                for t in ev:
                    if re.search(r"FLY|ABORT|THR|STAB .*stilt|LOST|ERR", t):
                        print(f"\n  {t}")
                msg = (f"\r  thr {thr:4.1f}% (target {target:4.1f}%)  tilt x {tx} y {ty}  pack {v:5.2f} V  link {age:3.1f}s  state {lk.state:<5}"
                       f"{'  LANDING' if landing else ''}   ")
                sys.stdout.write(msg)
                sys.stdout.flush()
            if landing and lk.state in ("IDLE", "OFF"):
                break
            if not lk.alive:
                print("\n  link object closed")
                break
        # land and wait for the firmware to finish the controlled descent
        print("\n  landing ...")
        lk.send("fly land")
        end = time.monotonic() + 20
        while time.monotonic() < end and lk.state not in ("IDLE", "OFF"):
            time.sleep(0.1)
        rig.safe_stop()
        started = False
    except KeyboardInterrupt:
        print("\n  Ctrl-C: controlled landing")
        try:
            lk.send("fly land")
            end = time.monotonic() + 20
            while time.monotonic() < end and lk.state not in ("IDLE", "OFF"):
                time.sleep(0.1)
        finally:
            rig.safe_stop()
            started = False
    except at.LinkError as e:
        print(f"\n  {e}")
        if started:
            rig.safe_stop()
        return 1
    finally:
        if keys:
            keys.close()
        lk.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
