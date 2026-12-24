#!/usr/bin/env python3
"""The only file you run:   python3 host/tune.py     (add --sim to try it with no hardware)

A menu: auto-tune, A/B test, try your own P and D, or change the port / throttle / lean.
Before any test: MKR in IDLE, stand strapped down, hand on the motor power kill.
"""
import glob
import sys

import auto_tune
import ab_test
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


cfg = dict(port=S.PORT, hold=S.HOLD, target=S.TARGET, direction=S.DIRECTION, rest=60)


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
            "--cooldown", cfg["rest"]]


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

  1  Auto-tune         finds P and D by itself (about 14 spin-ups, ~6 min)
  2  A/B test          compare two P/D sets, ABABA, with rests (about 8 min)
  3  Try my own P/D     type p6.5 or d0.39, press Enter to test
  4  Change port, throttle or lean
  q  Quit""")
        try:
            choice = input("choose: ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            return
        if choice in ("q", "quit", "exit"):
            return
        if choice == "1":
            kp, kd = pd_flags(ask("start from", "p5 d0.34"), (5.0, 0.34))
            run(auto_tune, [x for x in common()] + ["--mode", "autotune", "--start-kp", kp, "--start-kd", kd])
        elif choice == "2":
            a = ask("A", "p7.5 d0.62")
            b = ask("B", "p6 d0.368")
            order = ask("order", "ABABA")
            rest = ask("rest between runs, seconds", cfg["rest"])
            run(ab_test, [x for x in common()] + ["--a"] + a.split() + ["--b"] + b.split()
                + ["--pattern", order, "--rest", rest])
        elif choice == "3":
            kp, kd = pd_flags(ask("start with", "p6.5 d0.39"), (6.5, 0.39))
            run(auto_tune, [x for x in common()] + ["--mode", "manual", "--start-kp", kp, "--start-kd", kd])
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
        else:
            print("  type 1, 2, 3, 4 or q")


if __name__ == "__main__":
    # python3 host/tune.py --sim  must not leak into the engines twice
    sys.argv = [a for a in sys.argv if a != "--sim"]
    menu()
