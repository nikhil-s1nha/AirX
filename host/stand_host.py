#!/usr/bin/env python3
"""Laptop side of the ESC stand test.

Talks to the MKR through the XIAO (wired or ESP-NOW ground unit) or straight to
the MKR's USB port. Sends a heartbeat every 200 ms so the MKR keeps running, logs
every telemetry/step/event line to CSV, and stops the motor on Ctrl-C.

    pip install pyserial
    python stand_host.py --list
    python stand_host.py socket://192.168.4.1:3333         # Wi-Fi (join EDF-STAND first)
    python stand_host.py socket://192.168.4.1:3333 --auto  # on -> wait for ESC arm -> sweep -> off
    python stand_host.py COM7                              # wired USB instead

Ctrl-C at any time sends stop (Ctrl-C byte + "stop"), then "off".
"""
import argparse
import csv
import datetime as dt
import sys
import threading
import time

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    sys.exit("pyserial is missing: pip install pyserial")

CSV_HEADER = ["type", "host_s", "mkr_ms", "state", "step", "nsteps", "us",
              "duty_pct", "vpack_mV", "arm_sw", "v5_mV", "v5min_mV", "text"]


class Link:
    def __init__(self, port, baud, csv_path, verbose):
        # Accepts a serial port (COM7, /dev/ttyACM0) or a URL such as
        # socket://192.168.4.1:3333 for the XIAO's Wi-Fi mode.
        self.ser = serial.serial_for_url(port, baudrate=baud, timeout=0.1)
        self.wlock = threading.Lock()
        self.alive = True
        self.verbose = verbose
        self.events = []                       # recent '#' lines, for --auto
        self.ev_lock = threading.Lock()
        self.f = open(csv_path, "w", newline="")
        self.csv = csv.writer(self.f)
        self.csv.writerow(CSV_HEADER)
        self.t0 = time.monotonic()
        threading.Thread(target=self._reader, daemon=True).start()

    def send(self, line):
        with self.wlock:
            self.ser.write((line.strip() + "\n").encode("ascii", "ignore"))

    def send_break(self):
        with self.wlock:
            self.ser.write(b"\x03")
        self.send("stop")

    def heartbeat(self, period=0.2):
        def run():
            while self.alive:
                try:
                    self.send("hb")
                except serial.SerialException:
                    return
                time.sleep(period)
        threading.Thread(target=run, daemon=True).start()

    def _reader(self):
        buf = b""
        while self.alive:
            try:
                chunk = self.ser.read(256)
            except serial.SerialException as e:
                print(f"\n[serial error: {e}]")
                self.alive = False
                return
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                self._line(raw.decode("ascii", "replace").strip())

    def _line(self, s):
        if not s:
            return
        host_s = f"{time.monotonic() - self.t0:.3f}"
        parts = s.split(",")
        if parts[0] == "T" and len(parts) in (9, 11):
            # T,ms,state,step,nsteps,us,duty,vpack_mV,arm[,v5_mV,v5min_mV]
            v5 = parts[9:11] if len(parts) == 11 else ["", ""]
            self.csv.writerow(["T", host_s] + parts[1:9] + v5 + [""])
            if self.verbose:
                print(s)
        elif parts[0] in ("I", "P", "X"):
            # IMU / profile / XIAO stream lines: logged raw, not printed
            self.csv.writerow([parts[0], host_s] + [""] * 10 + [s])
        elif parts[0] == "S" and len(parts) == 7:
            # S,ms,step,nsteps,us,pct50,duty
            _, ms, step, n, us, pct, duty = parts
            self.csv.writerow(["S", host_s, ms, "", step, n, us, duty, "", "", "", "", ""])
            print(f"  step {step:>3}/{n}  {us} us  ({pct} %)")
        else:
            self.csv.writerow(["#", host_s] + [""] * 10 + [s])
            print(s)
            with self.ev_lock:
                self.events.append(s)
        self.f.flush()

    def wait_event(self, keys, timeout):
        """Wait for a '#' line containing any of keys. Returns the line or None."""
        end = time.monotonic() + timeout
        while time.monotonic() < end and self.alive:
            with self.ev_lock:
                for i, e in enumerate(self.events):
                    if any(k in e for k in keys):
                        del self.events[: i + 1]
                        return e
            time.sleep(0.05)
        return None

    def close(self):
        self.alive = False
        time.sleep(0.2)
        self.ser.close()
        self.f.close()


def safe_stop(link):
    try:
        link.send_break()
        time.sleep(0.3)
        link.send("off")
        time.sleep(0.8)                        # let the MKR finish the 0.5 s stop
    except Exception as e:                     # noqa: BLE001
        print(f"[could not send stop: {e}] -- pull the ARM plug")


def run_auto(link, args):
    with link.ev_lock:
        link.events.clear()
    link.send("status")
    time.sleep(0.5)
    link.send("on")
    print(f"ESC arming: waiting {args.arm_wait:.1f} s at 1000 us ...")
    time.sleep(args.arm_wait)
    with link.ev_lock:
        link.events.clear()
    link.send("sweep")
    started = link.wait_event(["SWEEP START", "ERR"], 3)
    if not started or "ERR" in started:
        print("Sweep did not start.")
        return
    done = link.wait_event(["SWEEP DONE", "ABORT"], args.max_time)
    print("Result:", done or "no end message (timeout)")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?",
                    help="serial port (COMx, /dev/ttyACM0) or socket://192.168.4.1:3333")
    ap.add_argument("--baud", type=int, default=115200, help="ignored by USB CDC ports")
    ap.add_argument("--list", action="store_true", help="list serial ports and exit")
    ap.add_argument("--auto", action="store_true", help="on, wait, sweep, off")
    ap.add_argument("--arm-wait", type=float, default=3.5, help="seconds at 1000 us before sweep")
    ap.add_argument("--max-time", type=float, default=120, help="--auto timeout for the sweep (s)")
    ap.add_argument("--no-hb", action="store_true", help="don't send heartbeats")
    ap.add_argument("-v", "--verbose", action="store_true", help="print 10 Hz telemetry too")
    ap.add_argument("-o", "--out", help="CSV path (default stand_YYYYmmdd_HHMMSS.csv)")
    args = ap.parse_args()

    if args.list or not args.port:
        for p in serial.tools.list_ports.comports():
            print(f"{p.device:20s} {p.description}")
        return

    out = args.out or dt.datetime.now().strftime("stand_%Y%m%d_%H%M%S.csv")
    link = Link(args.port, args.baud, out, args.verbose)
    print(f"Connected to {args.port}, logging to {out}. Ctrl-C = stop.")
    if not args.no_hb:
        link.heartbeat()
    time.sleep(0.3)

    try:
        if args.auto:
            run_auto(link, args)
            link.send("off")
            time.sleep(0.8)
        else:
            link.send("help")
            while link.alive:
                line = input()
                if line.strip().lower() in ("quit", "exit", "q"):
                    break
                if line.strip():
                    link.send(line)
    except (KeyboardInterrupt, EOFError):
        print("\nStopping ...")
        safe_stop(link)
    finally:
        try:
            link.send("off")
            time.sleep(0.8)
        except Exception:                      # noqa: BLE001
            pass
        link.close()
        print(f"Log saved: {out}")


if __name__ == "__main__":
    main()
