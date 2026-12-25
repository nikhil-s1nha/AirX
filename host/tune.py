#!/usr/bin/env python3
"""The only file you run:   python3 host/tune.py     (add --sim to try it with no hardware)

A menu: auto-tune, A/B test, try your own P and D, or change the port / throttle / lean.
Before any test: MKR in IDLE, stand strapped down, hand on the motor power kill.
"""
import glob
import sys

import auto_tune
import ab_test
import commission
from auto_tune import S

SIM = "--sim" in sys.argv
def find_mkr():
    """The USB number changes when the cable is replugged: pick the port that is streaming MKR telemetry."""
    try:
        import serial
    except ImportError:
        return None
    import time
    for p in sorted(glob.glob("/dev/cu.usbmodem*")):
        try:
            ser = serial.Serial(p, 115200, timeout=0.1)
            ser.write(b"\n")
            end, buf = time.time() + 1.5, b""
            while time.time() < end:
                buf += ser.read(1024)
            ser.close()
            if b"\nT," in buf or b"\nI," in buf:
                return p
        except Exception:                     # noqa: BLE001
            pass
    return None


cfg = dict(port=S.PORT, hold=S.HOLD, target=S.TARGET, direction=S.DIRECTION, rest=60, lpf=20.0, vanehz=0, ff=None)


def ask(prompt, default):
    got = input(f"  {prompt} [{default}]: ").strip()
    return got or str(default)


def run(engine, argv):
    """Run one engine with flags; always come back to the menu."""
    old = sys.argv
    sys.argv = ["tune"] + [str(x) for x in argv] + (["--sim"] if SIM else [])
    try:
        engine.main()
    except SystemExit as e:
        if e.code not in (None, 0):
            print(f"  (stopped: {e.code})")
    except KeyboardInterrupt:
        print("\n  stopped")
    finally:
        sys.argv = old


def common():
    return [cfg["port"], "--hold", cfg["hold"], "--target", cfg["target"], "--direction", cfg["direction"],
            "--cooldown", cfg["rest"]] + (["--vanehz", int(cfg["vanehz"])] if cfg["vanehz"] else []) \
        + (["--ff", cfg["ff"]] if cfg["ff"] is not None else [])


def pd_flags(value, default):
    """'p6.5 d0.39' -> (6.5, 0.39), keeping the default for whatever is missing."""
    kp, kd = ab_test.parse_pd(value.split(), *default)
    return kp, kd


def menu():
    if not SIM and cfg["port"].startswith("/dev/") and not glob.glob(cfg["port"]):
        found = find_mkr()
        if found:
            print(f"  {cfg['port']} is gone; the MKR is on {found}")
            cfg["port"] = found
    while True:
        print(f"""
AirX tuner      port {cfg['port']}
                throttle {cfg['hold']}%   lean {cfg['target']} deg toward {cfg['direction'].upper()}   rest {cfg['rest']:g} s between runs
                gyro filter {cfg['lpf']:g} Hz   vane rate {cfg['vanehz'] or 'not sent (MKR keeps its own)'}{' Hz' if cfg['vanehz'] else ''}

  1  Auto-tune         finds P and D by itself (about 14 spin-ups, ~6 min)
  2  A/B test          compare two P/D sets, ABABA, with rests (about 8 min)
  3  Try my own P/D     type p6.5 or d0.39, press Enter to test
  4  Change port, throttle, lean, gyro filter or vane rate
  5  Low-lag preset: vane rate 330 Hz + gyro filter 20 Hz (watch the servos for heat)
  6  Commission        the full stand check: pack sensor, thrust, X and Y gains, verify, report (~35 min)
  7  Guided tune       you watch each run and say calm / barely oscillating / wild; it raises P, then D
  8  Sweep             run a list of P/D pairs once each, ranked by how close the hold gets to the target
  9  Hover test        hold upright (0 deg) with the fan on for N seconds and report how still it stayed
  10 Hover sweep       the hover test for a list of P/D pairs, ranked by how still the stand stayed
  11 Height hold       hold a height with the ToF sensors (stand upright, target 100 mm below the hard stop) and report how well\n  q  Quit""")
        try:
            choice = input("choose: ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            return
        if choice in ("q", "quit", "exit"):
            return
        if choice == "1":
            kp, kd = pd_flags(ask("start from", "p6.75 d0.585"), (6.75, 0.585))
            run(auto_tune, [x for x in common()] + ["--mode", "autotune", "--start-kp", kp, "--start-kd", kd,
                              "--start-lpf", cfg["lpf"]])
        elif choice == "2":
            a = ask("A", "p6.75 d0.585")
            b = ask("B", "p8.4 d0.65")
            order = ask("order", "ABABA")
            rest = ask("rest between runs, seconds", cfg["rest"])
            run(ab_test, [x for x in common()] + ["--a"] + a.split() + ["--b"] + b.split()
                + ["--pattern", order, "--rest", rest, "--lpf", cfg["lpf"]])
        elif choice == "3":
            kp, kd = pd_flags(ask("start with", "p6.75 d0.585"), (6.75, 0.585))
            run(auto_tune, [x for x in common()] + ["--mode", "manual", "--start-kp", kp, "--start-kd", kd,
                              "--start-lpf", cfg["lpf"]])
        elif choice == "4":
            ports = sorted(glob.glob("/dev/cu.usbmodem*"))
            if ports:
                print("  USB ports found:", ", ".join(ports))
            print("  (Wi-Fi: socket://192.168.4.1:3333)")
            cfg["port"] = ask("port", cfg["port"])
            cfg["hold"] = float(ask("throttle %", cfg["hold"]))
            cfg["target"] = float(ask("lean degrees", cfg["target"]))
            cfg["direction"] = ask("lean toward v1/v2/v3/v4", cfg["direction"]).lower()
            cfg["rest"] = float(ask("rest between runs, seconds", cfg["rest"]))
            cfg["lpf"] = float(ask("gyro filter Hz (8..25, higher = less lag, more noise)", cfg["lpf"]))
            f = ask("feedforward N.m/rad (needs the new firmware; 0 = off, 2.1 = what the stand's data suggests, - = do not send)", "-" if cfg["ff"] is None else cfg["ff"])
            cfg["ff"] = None if f.strip() == "-" else float(f)
            cfg["vanehz"] = int(ask("vane rate Hz (50..330; 50 = the default, 330 cuts about 10 ms of lag; 0 = do not send)", cfg["vanehz"]))
        elif choice == "5":
            cfg["lpf"], cfg["vanehz"] = 20.0, 330
            print("  set: gyro filter 20 Hz, vane rate 330 Hz. Feel the servos after the first run: if they are hot or loud, use option 4 to set the vane rate to 50 (0 would not undo it).")
        elif choice == "6":
            rig = ask("rig: spring (the stand) or free (no spring)", "spring")
            holds = ask("thrust points, Hold %", "7.25,8,9")
            startp = ask("start the P search at (3 = from the beginning)", "3")
            run(commission, [cfg["port"], "--rig", rig, "--holds", holds, "--start-p", startp, "--target", cfg["target"], "--lpf", cfg["lpf"],
                             "--rest", cfg["rest"]] + (["--vanehz", int(cfg["vanehz"])] if cfg["vanehz"] else []))
        elif choice == "7":
            axes = ask("axes (x = V2/V4 leans, y = V1/V3 leans)", "x,y")
            pd = ask("D while P is being raised (0 = none, 0.05 = a hair)", "0.05")
            run(commission, [cfg["port"], "--guided", "--p-phase-d", pd, "--axes", axes, "--holds", ask("thrust points, Hold %", f"{cfg['hold']:g},8,9"),
                             "--target", cfg["target"], "--lpf", cfg["lpf"], "--rest", cfg["rest"]]
                + (["--vanehz", int(cfg["vanehz"])] if cfg["vanehz"] else []))
        elif choice == "8":
            lst = ask("P/D pairs", "p8 d0.9, p10 d1.1, p12 d1.3, p14 d1.5, p16 d1.7")
            run(commission, [cfg["port"], "--sweep", lst, "--axes", "x", "--holds", f"{cfg['hold']:g}", "--target", cfg["target"],
                             "--lpf", cfg["lpf"], "--rest", cfg["rest"]] + (["--vanehz", int(cfg["vanehz"])] if cfg["vanehz"] else []))
        elif choice == "9":
            secs = ask("seconds to hover", "10")
            xg = ask("X gains", "p4 d0.6")
            yg = ask("Y gains (Y has not been tuned; same as X by default)", xg)
            ox = ask("X torque offset N.m (cancels the stand's pull; 0 = off)", "0")
            oy = ask("Y torque offset N.m", "0")
            run(commission, [cfg["port"], "--hover", secs, "--hover-x", xg, "--hover-y", yg, "--holds", f"{cfg['hold']:g}", "--hover-ox", ox, "--hover-oy", oy] + [
                             "--lpf", cfg["lpf"], "--rest", cfg["rest"]] + (["--vanehz", int(cfg["vanehz"])] if cfg["vanehz"] else []))
        elif choice == "10":
            lst = ask("P/D pairs", "p6.75 d0.585, p5 d0.5, p4 d0.4, p5 d0.7, p6.75 d0.4")
            secs = ask("seconds per hover", "8")
            run(commission, [cfg["port"], "--hover-sweep", lst, "--hover", secs, "--holds", f"{cfg['hold']:g}",
                             "--lpf", cfg["lpf"], "--rest", cfg["rest"]] + (["--vanehz", int(cfg["vanehz"])] if cfg["vanehz"] else []))
        elif choice == "11":
            secs = ask("seconds to hold the height", "15")
            stop = ask("height of the hard stop in mm above the ToF zero (the target is set 100 mm below it)", "")
            if not stop:
                print("  I need the stop height: measure it or read it off the plotter's ToF height at the top, then run this again")
                continue
            run(commission, [cfg["port"], "--zhover", secs, "--zstop", stop, "--hover-x", ask("X/Y gains", "p4 d0.6"),
                             "--lpf", cfg["lpf"], "--rest", cfg["rest"]] + (["--vanehz", int(cfg["vanehz"])] if cfg["vanehz"] else []))
        else:
            print("  type 1-11 or q")


if __name__ == "__main__":
    # python3 host/tune.py --sim  must not leak into the engines twice
    sys.argv = [a for a in sys.argv if a != "--sim"]
    menu()
