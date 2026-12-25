#!/usr/bin/env python3
"""Automatic gain tuner for the AirX restrained stand.

Runs the firmware's own `leancheck` over and over with different gains, scores each
run from the stand's telemetry, and reports the best settings. Nothing to type or
download between trials. Needs only the Python standard library for Wi-Fi.

    # join the EDF-STAND Wi-Fi first, motor power ready to cut by hand
    python3 host/auto_tune.py                       # socket://192.168.4.1:3333, target 8 deg, Hold 8 %
    python3 host/auto_tune.py --target 10 --hold 8
    python3 host/auto_tune.py --manual              # type p6.5 / d0.39, Enter runs one leancheck, q quits
    python3 host/auto_tune.py --sim                 # no hardware: tests the tool against a model
    python3 host/auto_tune.py --analyze all_X.csv   # score leancheck runs in a panel CSV export

Safety (the tool adds no new way to run the motor; it only automates the panel's steps):
  * You must type GO. Stay at the stand with a hand on the motor power kill.
  * Gains are clamped to --max-kp / --max-kd / --lpf-min..--lpf-max before they are sent.
  * Heartbeat every 200 ms; if the link drops the firmware's own 1 s deadman stops the fan.
  * A trial is stopped if the lean passes --abort-lean, the firmware aborts, or you press Ctrl-C
    (Ctrl-C sends STOP, off and stab off).
  * A gain sweep stops early when a trial looks unstable (ringing or vane chatter).

Each trial: stab off -> cfg gains -> torque physics -> torque live -> stab on -> on -> wait for
ESC arming -> hold -> settle -> leancheck. The firmware stops the motor itself at the end.
"""
import argparse
import csv
import datetime as dt
import itertools
import json
import math
import os
import random
import re
import socket
import sys
import threading
import time

try:
    import tune_settings as S
except ImportError:        # run from another folder: fall back to the old defaults
    class S:
        MODE, PORT, HOLD, TARGET, DIRECTION = "autotune", "socket://192.168.4.1:3333", 7.25, 8.0, "v4"
        GYRO_FILTER, VANE_LIMIT, START_P, START_D, CUSTOM_P, CUSTOM_D = 10.0, 40.0, None, None, 6.5, 0.39


# ----------------------------------------------------------------------------- scoring

# A trial is judged on the same 7 s the firmware's leancheck runs. t = 0 is when it starts;
# the target ramps in at t = 1 s, holds until t = 3 s, then returns to upright.
WEIGHTS = dict(reach=3.0, over=1.0, final=2.0, ring=1.0, jitter=1.5, sat=0.5, track=2.0)
BAD_COST = 1e3


def movavg(ts, vs, width):
    """Centred moving average over a time window (seconds)."""
    out, lo, hi, acc = [], 0, 0, 0.0
    n = len(ts)
    for i in range(n):
        while hi < n and ts[hi] <= ts[i] + width / 2:
            acc += vs[hi]
            hi += 1
        while ts[lo] < ts[i] - width / 2:
            acc -= vs[lo]
            lo += 1
        out.append(acc / max(hi - lo, 1))
    return out


def _mean(xs):
    return sum(xs) / len(xs) if xs else float("nan")


def _sd(xs):
    if len(xs) < 2:
        return float("nan")
    m = _mean(xs)
    return math.sqrt(sum((x - m) ** 2 for x in xs) / len(xs))


def analyze(a_rec, b_rec, target, abort_lean=25.0, weights=WEIGHTS):
    """a_rec: [(t_s, lean_deg, target_deg)], b_rec: [(t_s, vane_a_deg, vane_b_deg, allocation)].

    Times are the MKR's own clock in seconds. Returns a dict of metrics plus 'cost'
    (lower is better). Returns cost BAD_COST with a 'flag' when there is not enough data.
    """
    m = dict(cost=BAD_COST, flag="", reach=None, over=None, final_err=None, ring=None,
             vane_hf=None, sat=None, max_lean=None, peak_move=None, baseline=None,
             hold_mean=None, hold_sd=None, hold_wob=None, track=None, idle_sd=None)
    rise = [t for t, _, tg in a_rec if tg > 0.05]
    if len(a_rec) < 40 or not rise:
        m["flag"] = "no-data"
        return m
    t0 = rise[0] - 1.0                      # the firmware ramps the target in at 1 s
    ts = [t - t0 for t, _, _ in a_rec]
    lean = [l for _, l, _ in a_rec]
    if ts[-1] < 6.5:
        m["flag"] = "short"
        return m
    sm = movavg(ts, lean, 0.3)
    base_w = [l for t, l in zip(ts, lean) if 0.2 <= t <= 1.0]
    baseline = _mean(base_w)
    idle_sd = _sd(base_w)                   # shaking before any command: the clearest sign of instability
    peak = max(s for t, s in zip(ts, sm) if 1.0 <= t <= 3.6)
    move = peak - baseline
    # Judge the hold, not the peak: a stand that flails through the target once has not tracked it.
    hold = [l - baseline for t, l in zip(ts, lean) if 1.4 <= t <= 3.0]
    hold_mean = _mean(hold)
    hold_sd = _sd(hold)
    # hold_sd also counts a slow creep toward the target (low P approaches slowly); hold_wob removes the straight-line trend
    ht = [t for t, l in zip(ts, lean) if 1.4 <= t <= 3.0]
    if len(hold) > 5:
        tm, hm = _mean(ht), _mean(hold)
        den = sum((t - tm) ** 2 for t in ht) or 1.0
        slope = sum((t - tm) * (v - hm) for t, v in zip(ht, hold)) / den
        hold_wob = _sd([v - slope * (t - tm) for t, v in zip(ht, hold)])
    else:
        hold_wob = hold_sd
    track = math.sqrt(_mean([(v - target) ** 2 for v in hold])) if hold else target
    reach_err = max(0.0, target - hold_mean) / target
    over = max(0.0, hold_mean - target) / target
    final_err = _mean([abs(l) for t, l in zip(ts, lean) if 6.0 <= t <= 7.0])
    ring = _sd([l for t, l in zip(ts, lean) if 4.5 <= t <= 7.0])
    max_lean = max(abs(l) for l in lean)
    norm = max(target, 2.0)

    hf = sat = 0.0
    if len(b_rec) >= 20:
        bt = [t - t0 for t, _, _, _ in b_rec]
        sq = []
        for col in (1, 2):
            v = [r[col] for r in b_rec]
            sv = movavg(bt, v, 0.2)
            sq += [(x - y) ** 2 for t, x, y in zip(bt, v, sv) if 0.2 <= t <= 7.0]
        hf = math.sqrt(_mean(sq)) if sq else 0.0
        al = [r[3] for r in b_rec if 0.2 <= r[0] - t0 <= 7.0]
        sat = sum(1 for x in al if x < 0.999) / max(len(al), 1)

    cost = (weights["reach"] * reach_err ** 2 + weights["over"] * over ** 2
            + weights["final"] * (final_err / norm) ** 2 + weights["ring"] * (ring / norm) ** 2
            + weights["jitter"] * (hf / 3.0) ** 2 + weights["sat"] * sat
            + weights["track"] * (track / norm) ** 2)
    flags = []
    if max_lean > abort_lean:
        flags.append("tilt")
    if idle_sd > 2.0:
        flags.append("shaking")
    if ring > 2.5 or hold_sd > 2.5:
        flags.append("ringing")
    if hf > 6.0:
        flags.append("buzz")
    m.update(cost=round(cost, 4), reach=round(1 - reach_err, 3), over=round(over, 3),
             final_err=round(final_err, 2), ring=round(ring, 2), vane_hf=round(hf, 2),
             sat=round(sat, 3), max_lean=round(max_lean, 1), peak_move=round(move, 2),
             baseline=round(baseline, 2), hold_mean=round(hold_mean, 2),
             hold_sd=round(hold_sd, 2), hold_wob=round(hold_wob, 2), track=round(track, 2), idle_sd=round(idle_sd, 2), flag=",".join(flags))
    return m


def unstable(m):
    return bool(m["flag"]) and m["flag"] != "short"


# ----------------------------------------------------------------------------- link

class LinkError(RuntimeError):
    pass


MIRROR_PORT = int(os.environ.get("AIRX_MIRROR", "4000"))     # 0 turns the plotter mirror off


class Mirror:
    """Local copy of everything the stand sends, so host/ground_station.py can show the plotter while the tuner runs:
    python3 host/ground_station.py socket://127.0.0.1:4000. Only stop/off/stab off/gnd/status are passed back to the stand."""
    ALLOWED = {"stop", "off", "stab off", "gnd", "status", "\x03"}

    def __init__(self, link, port):
        self.link, self.clients, self.closed = link, [], False
        self.srv = socket.socket()
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(("127.0.0.1", port))
        self.srv.listen(2)
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self):
        while not self.closed:
            try:
                c, _ = self.srv.accept()
            except OSError:
                return
            if self.closed:
                c.close()
                return
            c.settimeout(0.2)
            self.clients.append(c)
            threading.Thread(target=self._from_client, args=(c,), daemon=True).start()

    def _from_client(self, c):
        buf = b""
        while not self.closed and self.link.alive and c in self.clients:
            try:
                d = c.recv(1024)
            except socket.timeout:
                continue
            except OSError:
                break
            if not d:
                break
            buf += d
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                t = line.decode("ascii", "ignore").strip().lower()
                if t in self.ALLOWED or t == "\x03":
                    try:
                        self.link.send(t)
                    except Exception:             # noqa: BLE001
                        pass
        if c in self.clients:
            self.clients.remove(c)

    def close(self):
        """Free the port at the end of a run, so the next run's mirror can bind it and the plotter reconnects."""
        self.closed = True
        for c in list(self.clients):
            try:
                c.close()
            except OSError:
                pass
        self.clients.clear()
        try:
            self.srv.close()
        except OSError:
            pass

    def forward(self, data):
        for c in list(self.clients):
            try:
                c.sendall(data)
            except OSError:
                self.clients.remove(c)


class Link:
    """Line-oriented link to the MKR through the XIAO (socket://host:port) or a serial port."""

    def __init__(self, port, raw_path=None):
        self.port = port
        self.events = []                      # (host_s, text) for '# ...' lines
        self.a, self.b = [], []               # parsed A (stabilizer) / B (torque) telemetry
        self.h = []                           # parsed H rows of a ToF height hold: (s, phase, target_mm, height_mm, speed_mm_s, throttle_us, hover_us)
        self.state = ""
        self.thr_us = None                    # from the T line: the throttle pulse in us (1000 = motor at zero)
        self.pack_mv = None                   # from the T line: the A3 pack reading (0 until the divider is enabled)
        self.alive = True
        self.last_rx = time.monotonic()
        self.lock = threading.Lock()
        self.wlock = threading.Lock()
        self.raw = open(raw_path, "w") if raw_path else None
        self._open()
        self.mirror = None
        if MIRROR_PORT:
            try:
                self.mirror = Mirror(self, MIRROR_PORT)
            except OSError as e:
                print(f"[plotter mirror not started: {e}]")
        threading.Thread(target=self._reader, daemon=True).start()
        threading.Thread(target=self._heartbeat, daemon=True).start()

    # -- transport
    def _open(self):
        if self.port.startswith("socket://"):
            host, _, p = self.port[len("socket://"):].partition(":")
            self.sock = socket.create_connection((host, int(p or 3333)), timeout=5)
            self.sock.settimeout(0.2)
            self.ser = None
        else:
            try:
                import serial
            except ImportError:
                raise LinkError("serial ports need pyserial (pip install pyserial); Wi-Fi does not")
            self.ser = serial.Serial(self.port, 115200, timeout=0.1)
            self.sock = None
            # The first line after opening a USB port can be lost; flush it with a blank line.
            self.ser.write(b"\n")
            time.sleep(0.5)
            self.ser.reset_input_buffer()

    def _write(self, data):
        with self.wlock:
            try:
                if self.sock:
                    self.sock.sendall(data)
                else:
                    self.ser.write(data)
            except Exception as e:            # noqa: BLE001  (OSError, serial.SerialException)
                self.alive = False
                raise LinkError(f"link to the MKR lost ({e}). CUT MOTOR POWER BY HAND.")

    def send(self, line):
        self._write((line.strip() + "\n").encode("ascii", "ignore"))

    def send_break(self):
        self._write(b"\x03")

    def _heartbeat(self):
        while self.alive:
            try:
                self.send("hb")
            except Exception:                 # noqa: BLE001
                self.alive = False
                return
            time.sleep(0.2)

    def _reader(self):
        buf = b""
        while self.alive:
            try:
                chunk = self.sock.recv(4096) if self.sock else self.ser.read(256)
            except socket.timeout:
                continue
            except Exception:                 # noqa: BLE001
                self.alive = False
                return
            if self.sock and chunk == b"":
                self.alive = False
                return
            if not chunk:
                continue
            if self.mirror:
                self.mirror.forward(chunk)
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                self.on_line(raw.decode("ascii", "replace").strip())

    def close(self):
        self.alive = False
        if getattr(self, "mirror", None):
            self.mirror.close()
        time.sleep(0.25)
        try:
            (self.sock or self.ser).close()
        except Exception:                     # noqa: BLE001
            pass
        if self.raw:
            self.raw.close()

    # -- parsing (formats from the panel's decoder and the firmware's outf calls)
    def on_line(self, s):
        if not s:
            return
        self.last_rx = time.monotonic()
        head = s[0]
        if head == "#":
            with self.lock:
                self.events.append((time.monotonic(), s))
        else:
            p = s.split(",")
            try:
                if p[0] == "A" and len(p) >= 16:
                    # A,ms,mode,tx,ty,roll,wx,wy,wz,fx,fy,r,gain,tlx,tly,troll  (angles x10)
                    with self.lock:
                        self.a.append((int(p[1]) / 1000.0, int(p[4]) / 10.0, int(p[13]) / 10.0,
                                       int(p[3]) / 10.0, int(p[14]) / 10.0))
                elif p[0] == "B" and len(p) >= 17:
                    # B,ms,mode,shadow,thrust_mN,req_xyz(1e6),force_1..4,deg_1..4(x1000),alloc(x1000)
                    with self.lock:
                        self.b.append((int(p[1]) / 1000.0, int(p[13]) / 1000.0, int(p[15]) / 1000.0,
                                       int(p[16]) / 1000.0, int(p[4]) / 1000.0))
                elif p[0] == "H" and len(p) >= 8:
                    # H,ms,phase,target_mm,height_mm,speed_mm_s,throttle_us,hover_us,p,i,d
                    with self.lock:
                        self.h.append((int(p[1]) / 1000.0, p[2], int(p[3]), int(p[4]), int(p[5]), int(p[6]), int(p[7])))
                elif p[0] == "T" and len(p) >= 3:
                    self.state = p[2]
                    if len(p) >= 6:
                        self.thr_us = int(p[5])
                    if len(p) >= 8:
                        self.pack_mv = int(p[7])
            except (ValueError, IndexError):
                pass
        if self.raw and (head == "#" or s[:2] in ("A,", "B,", "T,", "L,", "H,")):
            self.raw.write(f"{time.monotonic():.3f} {s}\n")

    # -- helpers
    def mark(self):
        with self.lock:
            return len(self.events)

    def events_since(self, idx):
        with self.lock:
            return [t for _, t in self.events[idx:]]

    def wait(self, pattern, since, timeout):
        """Wait for a '# ...' line matching the regex; raise on '# ERR' or timeout."""
        rx = re.compile(pattern)
        end = time.monotonic() + timeout
        seen = since
        while time.monotonic() < end:
            if not self.alive:
                raise LinkError("link lost")
            with self.lock:
                new = [t for _, t in self.events[seen:]]
                seen = len(self.events)
            for t in new:
                if rx.search(t):
                    return t
                if t.startswith("# ERR"):
                    raise LinkError(t)
            time.sleep(0.02)
        raise LinkError(f"no reply matching /{pattern}/")

    def cmd(self, line, pattern, timeout=3.0):
        idx = self.mark()
        self.send(line)
        return self.wait(pattern, idx, timeout)

    def clear_telemetry(self):
        with self.lock:
            self.a.clear()
            self.b.clear()
            self.h.clear()


# ----------------------------------------------------------------------------- simulator

class SimLink(Link):
    """A stand model speaking the same text protocol, for testing the tool without hardware."""

    K = 3.15          # stand restoring torque, N*m/rad (about 0.055 N*m per degree)
    J = 0.03          # inertia, kg*m^2
    C = 0.30          # damping, N*m*s/rad
    EQ = -3.0         # rest lean, deg
    TQ_PER_DEG = 0.0228   # vane torque per degree of vane angle at the test thrust, N*m/deg
    GYRO_NOISE = 16.0     # deg/s sd at a 25 Hz filter

    def __init__(self, port, raw_path=None, seed=1):
        self.port = port
        self.events, self.a, self.b, self.h = [], [], [], []
        self.state = "OFF"
        self.alive = True
        self.last_rx = time.monotonic()
        self.lock = threading.Lock()
        self.raw = None
        self.rng = random.Random(seed)
        self.cfg = dict(tkpy=1.0, tkdy=0.25, tkpx=0.2223, tkdx=0.1482, tlimit=40.0, tlinear=45.0, sglpf=25.0)
        self.zero_fail = 1                    # first gyro zero is refused, to exercise the retry
        self.pack_mv, self.thr_us, self.fly = 24000, 1000, False
        self.stab = False
        self.live = False
        self.zeroed = False
        self.t_ms = 100000

    def close(self):
        self.alive = False

    def send_break(self):
        pass

    def _ev(self, s):
        self.on_line(s)

    def send(self, line):
        parts = line.strip().lower().split()
        if not parts or parts[0] == "hb":
            return
        c = parts[0]
        if c in ("stop", "x"):
            self.state, self.stab = "OFF", False
            self._ev("# ABORT user (not running)")
        elif c == "off":
            self.state = "OFF"
            self._ev("# OFF (no pulses, A5 low)")
        elif c == "stab" and parts[1:] == ["off"]:
            self._ev("# STAB off: user" if self.stab else "# STAB already off")
            self.stab = False
        elif c == "stab" and parts[1:] == ["on"]:
            self.stab = True
            self._ev("# STAB ON sim")
        elif c == "stab" and parts[1:2] == ["level"]:
            self._ev("# STAB level trim -42/10 31/10 deg (until reset)")
        elif c == "torque" and parts[1:2] == ["zero"]:
            if self.zero_fail:
                self.zero_fail -= 1
                self._ev("# ERR gyro zero: keep rig still, fan OFF")
                return
            self.zeroed = True
            self._ev("# TZERO 1 0 0 0")
        elif c == "torque" and parts[1:2] == ["physics"]:
            self._ev("# TCFG 1 1 0 1 0 0")
        elif c == "torque" and parts[1:2] == ["live"]:
            self.live = self.zeroed
            self._ev("# TCFG 1 0 0 1 0 0" if self.zeroed else "# ERR torque live needs a zeroed gyro")
        elif c == "torque" and parts[1:2] == ["status"]:
            for k, v in self.cfg.items():
                self._ev(f"# TPAR {k} {round(v * 1e6)}")
            self._ev("# TCFG-END")
        elif c == "cfg" and len(parts) == 3 and parts[1].startswith("th") and not parts[1].startswith("thr"):
            self._ev("# THOLD kp 20/100 ki 10/100 kd 15/100, clamp 1100..1750 us, target 200 mm, rate 150 mm/s, ceiling 290 mm, hover find")
        elif c == "tof" and len(parts) == 1:
            self._ev("# TOF1 ok @0x30 5 mm (status 0), TOF2 ok @0x31 6 mm (status 0)")
            self._ev("# TOF budget 33 ms, offset 0 mm, filter a 50/100 gate 80 mm median on, height 4 mm, stream off")
        elif c == "tof" and parts[1:2] == ["zero"]:
            self._ev("# TOF1 zeroing: keep it still (~0.5 s)")
        elif c == "thold":
            self.state = "THOLD"
            self._ev("# THOLD START target 200 mm, finding hover, clamp 1100..1750 us, kp 20/100 ki 10/100 kd 15/100")
        elif c == "land" and self.state == "THOLD":
            self.state = "IDLE"
        elif c == "cfg" and len(parts) == 3:
            if self.stab:
                self._ev("# ERR stop stabilizer before changing torque-mode settings")
            elif parts[1] in ("tkpy", "tkdy", "tkpx", "tkdx", "tlimit", "tlinear", "tkox", "tkoy", "tkffx", "tkffy"):
                self.cfg[parts[1]] = float(parts[2])
                self._ev(f"# TPAR {parts[1]} {round(float(parts[2]) * 1e6)}")
            elif parts[1] == "sglpf":
                self.cfg["sglpf"] = float(parts[2])
                self._ev(f"# STAB sign -1 roll sign 1, sched on, stilt 40, gyro LSM lpf {round(float(parts[2]))} Hz, imax 5")
        elif c == "cfg" and len(parts) == 3 and parts[1] == "vlim":
            self._ev(f"# VCAL-NOW sim vlim {parts[2]}")
        elif c == "vanehz":
            self._ev(f"# vanehz {parts[1] if len(parts) > 1 else ''}")
        elif c == "on":
            self.state = "IDLE"
            self._ev("# ON 1000 us @ 50 Hz, ESC arming 3000 ms")
        elif c == "hold":
            self.state = "HOLD"
            self.on_line("T,0,HOLD,1,1,1600,8.0,22400,0")
        elif c == "fly" and parts[1:2] == ["on"]:
            self.fly = True
            self._ev("# FLY ON: link silent 1500 ms or pack < 21.8 V -> controlled descent (120 us/s)")
        elif c == "fly" and parts[1:2] == ["land"]:
            self._ev("# FLY DESCENT (pilot land): throttle down 120 us/s")
            self.state = "IDLE"
        elif c == "thr":
            self._ev(f"# THR target {1000 + int(float(parts[1]) * 10)} us ({parts[1]} % throttle)")
        elif c == "leancheck":
            tgt = next((float(x) for x in parts[1:] if not x.startswith("v")), 2.0)
            d = next((int(x[1]) for x in parts[1:] if x.startswith("v")), 1)
            self._leancheck(tgt, d)

    def _leancheck(self, target, direction=1):
        if self.state != "HOLD" or not self.stab or not self.live:
            self._ev("# ERR leancheck: needs an existing steady Hold")
            return
        axis, sgn = (1 if direction in (2, 4) else 0), (-1 if direction in (3, 4) else 1)
        gk = ("tkpy", "tkdy") if axis == 0 else ("tkpx", "tkdx")
        kp, kd, lim = self.cfg[gk[0]], self.cfg[gk[1]], self.cfg["tlimit"]
        noise = self.GYRO_NOISE * math.sqrt(self.cfg["sglpf"] / 25.0)
        th, om, sp, va = math.radians(self.EQ), 0.0, 0.0, 0.0    # va: servo-lagged vane angle
        start = self.EQ
        self._ev(f"# LEANCHECK start: {target:.1f} deg toward V{direction}; body Y Kp {kp:.3f} Kd {kd:.3f}; auto-stop in 7 s")
        dt_, t, nlog = 0.01, 0.0, 0
        peak, past, fsum, fcnt, lim_n, n = -180.0, 0.0, 0.0, 0, 0, 0
        while t < 7.0:
            tgt = target if 1.0 <= t < 3.0 else 0.0
            sp += max(-20 * dt_, min(20 * dt_, tgt - sp))
            gyro = math.degrees(om) + self.rng.gauss(0, noise)
            tau = kp * math.radians(sp - math.degrees(th)) - kd * math.radians(gyro)
            vane = tau / self.TQ_PER_DEG
            scale = 1.0 if abs(vane) <= lim else lim / abs(vane)
            vane *= scale
            va += (vane - va) * min(1.0, dt_ / 0.045)            # servo + frame delay
            tau_eff = va * self.TQ_PER_DEG
            alpha = (tau_eff - self.K * (th - math.radians(self.EQ)) - self.C * om) / self.J
            om += alpha * dt_
            th += om * dt_
            lean = math.degrees(th)
            t += dt_
            n += 1
            lim_n += scale < 0.999
            if 1.0 <= t < 3.0:
                peak = max(peak, lean)
            if t >= 3.0:
                past = max(past, -lean)
            if t >= 6.0:
                fsum += abs(lean)
                fcnt += 1
            if n % 4 == 0:                         # 25 Hz telemetry
                ms = self.t_ms + int(t * 1000)
                ty = sgn * lean if axis == 0 else 0.0           # lean along the direction = sgn*ty (axis 0) or -sgn*tx
                tx = -sgn * lean if axis == 1 else 0.0
                tgx = sgn * sp if axis == 0 else 0.0
                tgy = sgn * sp if axis == 1 else 0.0
                self.on_line(f"A,{ms},1,{round(tx * 10)},{round(ty * 10)},0,0,0,0,0,0,0,100,{round(tgx * 10)},{round(tgy * 10)},0")
                # B,ms,mode,shadow,thrust_mN,req_x,req_y,req_z,force1..4,deg1..4(x1000),alloc(x1000)
                self.on_line(",".join(str(x) for x in (
                    "B", ms, 1, 0, 17060, 0, round(tau_eff * 1e6), 0, 0, round(tau_eff * 1000), 0, 0,
                    0, round(-vane * 1000), 0, round(vane * 1000), round(scale * 1000))))
        self.t_ms += 12000
        self._ev("# STAB off: off")
        self._ev("# STOPPING, pulses off in 0.5 s")
        self._ev(f"# LEANCHECK result: start {start:.1f} deg, peak during lean {peak:.1f} deg (target {target:.1f})")
        self._ev(f"# LEANCHECK return: crossed upright by {past:.1f} deg; final error {fsum / max(fcnt, 1):.2f} deg; "
                 f"limited {round(100 * lim_n / n)}%; motor stopped")
        self.state, self.stab = "OFF", False
        self._ev("# OFF (no pulses, A5 low)")


# ----------------------------------------------------------------------------- rig

class Rig:
    def __init__(self, link, args):
        self.link, self.args = link, args
        self.sim = isinstance(link, SimLink)
        self.orig = dict(tkpx=0.2223, tkdx=0.1482, tkpy=0.2223, tkdy=0.1482)   # replaced by the stand's values

    def sleep(self, s):
        time.sleep(0.01 if self.sim else s)

    def stab_off(self):
        for i in range(3):                    # the first line after opening a USB port can be lost
            try:
                self.link.cmd("stab off", r"^# STAB (off:|already off)")
                return
            except LinkError:
                if i == 2:
                    raise

    def safe_stop(self):
        try:
            self.link.send_break()
            self.link.send("stop")
            time.sleep(0.2)
            self.link.send("off")
            self.link.send("stab off")
            time.sleep(0.8)
        except Exception as e:                # noqa: BLE001
            print(f"[could not send stop: {e}] -- CUT MOTOR POWER BY HAND")

    def zero_gyro(self, tries=6):
        """The firmware refuses unless every gyro axis reads under 5 deg/s, so retry while the stand settles."""
        self.stab_off()
        # With the pulses off an ESC beeps "no signal" every few seconds and each beep shakes the motor and fails the zero.
        # Pulses on at 1000 us (motor at zero) let it arm and go quiet.
        try:
            self.link.cmd("on", r"^# (ON |already ON)", 3.0)
            self.sleep(4.0)
        except LinkError as e:
            print(f"  note: could not arm the ESC before the gyro zero ({e})")
        for i in range(tries):
            try:
                self.link.cmd("torque zero", r"^# TZERO ", 8.0)
                return
            except LinkError as e:
                if "keep rig still" not in str(e) or i == tries - 1:
                    raise LinkError(f"{e}  (hands off the stand, fan off, no vibration; wait for the ESC start-up beeps to finish: they shake the motor)")
                print(f"  gyro zero refused ({e}); waiting for the stand to settle ({i + 1}/{tries - 1}) ...")
                self.sleep(2.5)

    def set_vane_limits(self, args):
        """Vane angle limit (cfg vlim) and, optionally, the servo frame rate. Motor must be stopped."""
        for line in (f"cfg vlim {args.vlim:g}", f"vanehz {args.vanehz}" if args.vanehz else None):
            if not line:
                continue
            idx = self.link.mark()
            self.link.send(line)
            self.sleep(0.6)
            err = [t for t in self.link.events_since(idx) if t.startswith("# ERR")]
            if err:
                raise LinkError(f"{line}: {err[0]}")
            print(f"  sent: {line}")

    def read_params(self):
        idx = self.link.mark()
        self.link.send("torque status")
        self.link.wait(r"^# TCFG-END", idx, 4.0)
        out = {}
        for t in self.link.events_since(idx):
            m = re.match(r"^# TPAR (\w+) (-?\d+)", t)
            if m:
                out[m.group(1)] = int(m.group(2)) / 1e6
        return out

    def set_params(self, p):
        a = self.args
        if not (0 < p["tkpy"] <= a.max_kp and 0.0 <= p["tkdy"] <= a.max_kd
                and a.lpf_min <= p["sglpf"] <= a.lpf_max):
            raise LinkError(f"refusing out-of-bounds gains {p}")
        self.stab_off()
        _, _, _, tuned, other = direction_info(a.direction)
        # tuned axis gets the candidate; the other axis is matched only in the "other axis matched" runs,
        # otherwise it is put back to what the stand had when the tool started.
        for k, want in ((tuned[0], p["tkpy"]), (tuned[1], p["tkdy"]),
                        (other[0], p["tkpy"] if p.get("xm") else self.orig[other[0]]),
                        (other[1], p["tkdy"] if p.get("xm") else self.orig[other[1]])):
            self.link.cmd(f"cfg {k} {want:g}", rf"^# TPAR {k} {round(want * 1e6)}\b")
        self.link.cmd(f"cfg sglpf {p['sglpf']:g}", rf"gyro \w+ lpf {round(p['sglpf'])} Hz")
        ff = getattr(a, "ff", None)
        if ff is not None:                    # feedforward N.m/rad for the tuned axis (0 = off); needs firmware with tkffx/tkffy
            key = "tkffx" if tuned[0] == "tkpx" else "tkffy"
            self.link.cmd(f"cfg {key} {ff:g}", rf"^# TPAR {key} {round(ff * 1e6)}\b")

    def trial(self, p):
        """Run one leancheck at gains p. Returns (metrics, firmware_result_dict)."""
        a, lk = self.args, self.link
        self.set_params(p)
        lk.cmd("torque physics", r"^# TCFG ")
        lk.cmd("torque live", r"^# TCFG \d 0 ")
        lk.cmd("stab on", r"^# STAB ON")
        if not a.no_level:
            # leancheck refuses to start more than 5 deg from "upright", and this stand rests tilted.
            # Same as the panel's Level here: upright := the pose it rests in now, fan off.
            lk.cmd("stab level", r"^# STAB level trim", 3.0)
        lk.cmd("on", r"^# (ON |already ON)", 3.0)
        self.sleep(a.arm_wait)
        idx = lk.mark()
        lk.send(f"hold {a.hold:g}")
        end = time.monotonic() + 4
        while not (lk.state in ("HOLD", "3")) and time.monotonic() < end:
            if any(t.startswith("# ERR") for t in lk.events_since(idx)):
                raise LinkError([t for t in lk.events_since(idx) if t.startswith("# ERR")][0])
            time.sleep(0.05)
        if lk.state not in ("HOLD", "3"):
            raise LinkError("Hold did not start")
        self.sleep(a.settle)
        if not a.no_level:
            # Thrust shifts the rest pose, so level again now that the fan is on: "upright" is the pose
            # the stand holds under thrust, not the fan-off pose from before.
            lk.cmd("stab level", r"^# (STAB level trim|ERR)", 3.0)
            self.sleep(0.8)
        lk.clear_telemetry()
        for attempt in range(4):
            idx = lk.mark()
            lk.send(f"leancheck {a.target:g} {a.direction}")
            try:
                lk.wait(r"^# LEANCHECK start", idx, 3.0)
                break
            except LinkError as e:
                if "near upright" in str(e) and attempt < 3:
                    print("  stand is more than 5 deg off level under the fan; waiting 1.5 s and retrying")
                    self.sleep(1.5)
                    continue
                raise
        deadline = time.monotonic() + 14
        tripped = ""
        while time.monotonic() < deadline:
            if not lk.alive:
                raise LinkError("link lost during trial")
            ev = lk.events_since(idx)
            if any("LEANCHECK return" in t for t in ev):
                break
            if any(re.search(r"ABORT|TRIP|torque .*invalid|deadline", t) for t in ev):
                tripped = next(t for t in ev if re.search(r"ABORT|TRIP|torque .*invalid|deadline", t))
                break
            with lk.lock:
                last = lk.a[-1] if lk.a else None
            if last and (abs(last[1]) > a.abort_lean or abs(last[3]) > a.abort_lean):
                self.safe_stop()
                tripped = f"lean {last[1]:.1f}/{last[3]:.1f} deg passed --abort-lean"
                break
            time.sleep(0.05)
        else:
            self.safe_stop()
            tripped = "trial timed out"
        self.sleep(1.0)
        ev = lk.events_since(idx)
        fw = {}
        for t in ev:
            m = re.search(r"result: start (-?[\d.]+) deg, peak during lean (-?[\d.]+) deg", t)
            if m:
                fw["fw_start"], fw["fw_peak"] = float(m.group(1)), float(m.group(2))
            m = re.search(r"crossed upright by (-?[\d.]+) deg; final error (-?[\d.]+) deg; limited (\d+)%", t)
            if m:
                fw["fw_past"], fw["fw_final"], fw["fw_limited"] = float(m.group(1)), float(m.group(2)), int(m.group(3))
        with lk.lock:
            _, axis, sign, _, _ = direction_info(a.direction)
            a_rec = [(t, sign * (ty if axis == 0 else -tx), sign * (tgx if axis == 0 else tgy))
                     for t, ty, tgx, tx, tgy in lk.a]
            b_rec = [(t, va, vb, al) for t, va, vb, al, _ in lk.b]
        m = analyze(a_rec, b_rec, a.target, a.abort_lean)
        dropped = [t for t in ev if "stand link LOST" in t or "STOP NOT DELIVERED" in t]
        if dropped:
            # the radio dropped during this trial: whatever the data shows says nothing about the gains
            m["flag"] = "refused"
            fw["note"] = "radio link dropped during the trial"
            tripped = ""
        if tripped:
            m["flag"] = (m["flag"] + "," if m["flag"] else "") + "aborted"
            m["cost"] = max(m["cost"], BAD_COST / 10)
            fw["note"] = tripped
        try:
            self.stab_off()
        except LinkError:
            pass
        return m, fw


# ----------------------------------------------------------------------------- search

def stages(args, best):
    """Yield (name, [param dicts]) lazily so later stages can start from the best so far."""
    yield "filter x damping", [dict(sglpf=f, tkdy=d) for f, d in itertools.product(
        [10, 15, 25], [0.5, 0.3, 0.15])]
    yield "pull", [dict(tkpy=kp) for kp in (1.0, 1.5, 2.0)]
    if not args.no_refine:
        kd = best()["tkdy"]
        yield "damping refine", [dict(tkdy=round(min(max(kd * s, 0.05), args.max_kd), 3))
                                 for s in (0.7, 1.0, 1.4)]


HARD = ("buzz", "tilt", "aborted", "refused", "no-data")


def direction_info(name):
    """'v1'..'v4' -> (number, axis, sign, tuned gain keys, other-axis gain keys).
    V1/V3 lean along body x and are controlled by the Y gains; V2/V4 by the X gains."""
    n = int(name[1])
    axis = 1 if n in (2, 4) else 0
    sign = -1.0 if n in (3, 4) else 1.0
    tuned = ("tkpy", "tkdy") if axis == 0 else ("tkpx", "tkdx")
    other = ("tkpx", "tkdx") if axis == 0 else ("tkpy", "tkdy")
    return n, axis, sign, tuned, other


def hard_fail(row):
    return any(f in row["flag"] for f in HARD) or row["reach"] is None


def pick_best(rows, goal):
    """Prefer settings that reached the goal without ringing (lowest cost); else the one that got closest."""
    ok = [r for r in rows if not hard_fail(r) and not r.get("xm")]
    calm = [r for r in ok if "ringing" not in r["flag"]]
    pool = calm or ok
    if not pool:
        return None
    reached = [r for r in pool if r["reach"] >= goal]
    if reached:
        return min(reached, key=lambda r: r["cost"])
    top = max(r["reach"] for r in pool)
    return min((r for r in pool if r["reach"] >= top - 0.05), key=lambda r: r["cost"])


def tune_d(run, p, row, args):
    """Hill-climb kd at a fixed kp to settle the response (ringing, overshoot, vane chatter)."""
    best_p, best_row = dict(p), row
    for factor in (1.5, 1 / 1.5):
        cur, improved = dict(best_p), False
        for _ in range(3):
            kd = round(min(max(cur["tkdy"] * factor, 0.05), args.max_kd), 3)
            if kd == cur["tkdy"]:
                break
            q = dict(cur, tkdy=kd)
            r = run(q, "tune D")
            if hard_fail(r) or r["cost"] >= best_row["cost"] - args.margin:
                break
            best_p, best_row, cur, improved = dict(q), r, q, True
        if improved:
            break
    return best_p, best_row


def pd_search(run, state, args, rows):
    """Push P until the stand reaches the target, then tune D to settle it (repeat if ringing blocked P)."""
    goal = args.reach
    lpf = args.start_lpf
    base = dict(tkpy=args.start_kp, tkdy=args.start_kd, sglpf=lpf)
    r0 = run(dict(base), "baseline (current gains)")
    if hard_fail(r0):
        print("    the starting gains already misbehave; fix that before tuning")
        state["best"], state["cost"] = base, r0["cost"]
        return
    k = args.kd_base                         # while pushing P keep kd = k * sqrt(kp), constant damping ratio
    kp = max(args.start_kp, 1.0)
    for rnd in range(3):
        last, why = None, ""
        while True:
            kd = min(max(k * math.sqrt(kp), 0.05), args.max_kd)
            p = dict(tkpy=round(kp, 3), tkdy=round(kd, 3), sglpf=lpf)
            row = run(p, "push P")
            if hard_fail(row):
                why = "went unstable"
                break
            last = (p, row)
            if row["reach"] >= goal:
                why = "reached the target"
                break
            if "ringing" in row["flag"]:
                why = "started ringing"
                break
            if kp >= args.max_kp - 1e-9:
                why = "hit the kp ceiling"
                break
            kp = min(round(kp * 1.5, 3), args.max_kp)
        if last is None:
            print("    the very first push was unstable; stopping")
            break
        p, row = last
        print(f"\n  P stage ended ({why}) at kp {p['tkpy']:g}: reached {row['reach'] * 100:.0f}% of the target")
        p, row = tune_d(run, p, row, args)
        print(f"  D stage: kd {p['tkdy']:g} -> reached {row['reach'] * 100:.0f}%, ring {row['ring']} deg, "
              f"final error {row['final_err']} deg")
        finalists = [dict(p)]
        if why in ("reached the target", "started ringing") and args.backoff < 1:
            # Back P off a little and settle with D: more margin before it rings.
            kb = round(p["tkpy"] * args.backoff, 3)
            ratio = p["tkdy"] / math.sqrt(p["tkpy"])
            pb = dict(tkpy=kb, tkdy=round(min(max(ratio * math.sqrt(kb), 0.05), args.max_kd), 3), sglpf=lpf)
            print(f"\n  backing P off to kp {kb:g} and tuning D there")
            rb = run(pb, "back off P")
            if not hard_fail(rb):
                pb, rb = tune_d(run, pb, rb, args)
                finalists.append(dict(pb))
        state["finalists"] = finalists
        if row["reach"] >= goal and "ringing" not in row["flag"]:
            break
        if why == "started ringing" and "ringing" not in row["flag"] and p["tkpy"] < args.max_kp - 1e-9:
            k, kp = p["tkdy"] / math.sqrt(p["tkpy"]), min(round(p["tkpy"] * 1.5, 3), args.max_kp)
            print("  D settled the ringing, so pushing P further")
            continue
        break
    best = pick_best(rows, goal)
    if best:
        state["best"] = dict(tkpy=best["tkpy"], tkdy=best["tkdy"], sglpf=best["sglpf"])
        state["cost"] = best["cost"]


def tune(rig, args, outdir, rows, state):
    """Runs the search. rows/state are filled in place so a partial result survives an error."""
    cache = {}

    def key(p):
        return (round(p["tkpy"], 3), round(p["tkdy"], 3), round(p["sglpf"], 1), int(bool(p.get("xm"))))

    state.update(best=dict(tkpy=args.start_kp, tkdy=args.start_kd, sglpf=args.start_lpf), cost=None, noise=0.03)

    def run(p, stage):
        k = key(p)
        if k in cache:
            return cache[k]
        n = len(rows) + 1
        print(f"\n[{n}] {stage}: kp {p['tkpy']:g}  kd {p['tkdy']:g}  gyro filter {p['sglpf']:g} Hz"
              f"{'  X gains matched' if p.get('xm') else ''}  -> leancheck {args.target:g}")
        try:
            m, fw = rig.trial(p)
            state["refused"] = 0
        except LinkError as e:
            if "near upright" not in str(e):
                raise
            state["refused"] = state.get("refused", 0) + 1
            print(f"    refused by the firmware ({e}); skipping this setting")
            if state["refused"] >= 2:
                raise LinkError("the stand would not hold within 5 deg of level twice in a row: "
                                "strap it down level, or raise the X gains (--match-x)")
            rig.safe_stop()
            m = analyze([], [], args.target)
            m["flag"], fw = "refused", {}
        p = {k: v for k, v in p.items() if k != "xm"}
        row = dict(trial=n, stage=stage, xm=int(bool(k[3])), **p, **m, **fw)
        rows.append(row)
        cache[k] = row
        print(f"    cost {m['cost']:.3f}  shake-before {m['idle_sd']} deg  held {m['hold_mean']} +/- {m['hold_sd']} deg  reached {m['reach']}  overshoot {m['over']}  final err {m['final_err']} deg  "
              f"ring {m['ring']} deg  vane chatter {m['vane_hf']} deg  limited {m['sat']}  {m['flag'] or 'ok'}")
        if fw.get("note"):
            print(f"    note: {fw['note']}")
        _write_results(rows, outdir)
        rig.sleep(args.cooldown)
        return row

    if args.method == "pd":
        pd_search(run, state, args, rows)
        if state.get("cost") is None:
            return
        finalists = state.get("finalists") or [state["best"]]
        reps = max(args.confirm, 1)
        print(f"\nconfirming {len(finalists)} candidate(s), {reps} run(s) each ...")
        scored = []
        for i, fp in enumerate(finalists):
            rs = []
            for j in range(reps):
                cache.pop(key(fp), None)
                rs.append(run(dict(fp), f"confirm {'ABC'[i]}{j + 1}"))
            mc = sum(r["cost"] for r in rs) / len(rs)
            mr = sum(r["reach"] or 0 for r in rs) / len(rs)
            bad = any(hard_fail(r) or "ringing" in r["flag"] for r in rs)
            scored.append((fp, mc, mr, bad))
            print(f"  candidate {'ABC'[i]}: kp {fp['tkpy']:g} kd {fp['tkdy']:g} -> mean cost {mc:.3f}, "
                  f"mean reach {mr * 100:.0f}%" + ("  (rang or failed in a run)" if bad else ""))
        ok = [c for c in scored if not c[3] and c[2] >= 0.85 * args.reach]
        fp, mc, mr, _ = min(ok, key=lambda c: c[1]) if ok else max(scored, key=lambda c: c[2])
        state["best"], state["cost"], state["confirm_cost"], state["confirmed"] = dict(fp), mc, mc, True
    else:
        # Baseline twice: the gap between them is the run-to-run noise a change must beat.
        r1 = run(dict(state["best"]), "baseline")
        cache.pop(key(state["best"]))
        r2 = run(dict(state["best"]), "baseline repeat")
        state["cost"] = (r1["cost"] + r2["cost"]) / 2
        state["noise"] = max(0.03, abs(r1["cost"] - r2["cost"]))
        print(f"\nbaseline cost {state['cost']:.3f}; run-to-run noise about {state['noise']:.3f}. "
              f"A setting only wins if it beats that.")
        if unstable(r1) or unstable(r2):
            print("Baseline already looks unstable (flags above); stopping before trying other gains.")
            return

        for name, variants in stages(args, lambda: state["best"]):
            stop_stage = False
            for v in variants:
                p = dict(state["best"], **v)
                if key(p) in cache and key(p) != key(state["best"]):
                    continue
                if key(p) == key(state["best"]):
                    continue
                row = run(p, name)
                if row["cost"] < state["cost"] - state["noise"] and not unstable(row):
                    state["best"], state["cost"] = p, row["cost"]
                    print(f"    new best (cost {row['cost']:.3f})")
                if unstable(row) and name == "pull":
                    print("    unstable: not trying higher kp")
                    stop_stage = True
                if stop_stage:
                    break
    if args.confirm > 0 and not state.get("confirmed"):
        print(f"\nconfirming the best {args.confirm} more times ...")
        costs = []
        for i in range(args.confirm):
            cache.pop(key(state["best"]), None)
            costs.append(run(dict(state["best"]), f"confirm {i + 1}")["cost"])
        state["confirm_cost"] = sum(costs) / len(costs)
    if args.match_x:
        print("\ntrying the same gains on the X axis (tkpx/tkdx) ...")
        costs, flags = [], []
        for i in range(2):
            p = dict(state["best"], xm=1)
            cache.pop(key(p), None)
            row = run(p, f"x matched {i + 1}")
            costs.append(row["cost"])
            flags.append(row["flag"])
        state["xm_cost"], state["xm_flags"] = sum(costs) / len(costs), flags


def _write_results(rows, outdir):
    if not rows:
        return
    cols = []
    for r in rows:
        for k in r:
            if k not in cols:
                cols.append(k)
    with open(os.path.join(outdir, "results.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        w.writerows(rows)


# ----------------------------------------------------------------------------- offline analysis

def analyze_panel_csv(path, target_hint=None):
    """Score every leancheck run found in a panel 'Download log (CSV, all data)' export."""
    sig = {}
    with open(path) as f:
        for row in csv.reader(f):
            if row and row[0] != "signal":
                try:
                    sig.setdefault(row[0], []).append((float(row[1]), float(row[2])))
                except (ValueError, IndexError):
                    pass
    need = ("stab/lean_x_deg", "stab/target_lean_x_deg")
    if not all(k in sig for k in need):
        print("this CSV has no stabilizer telemetry")
        return
    tgt = sig["stab/target_lean_x_deg"]
    nz = sorted(t for t, v in tgt if abs(v) > 0.1)
    runs = [[nz[0]]] if nz else []
    for t in nz[1:]:
        (runs[-1].append(t) if t - runs[-1][-1] <= 5 else runs.append([t]))
    for r in runs:
        t0 = r[0] - 1.0
        sel = lambda s: [(t, v) for t, v in sig.get(s, []) if t0 - 1 <= t <= t0 + 8.5]
        lean, target = sel("stab/lean_x_deg"), dict(sel("stab/target_lean_x_deg"))
        a_rec = [(t, v, target.get(t, 0.0)) for t, v in lean]
        tmax = max(target.values())
        b = {s: dict(sel(s)) for s in ("torque/target_V2", "torque/target_V4", "torque/allocation_scale")}
        b_rec = [(t, b["torque/target_V2"].get(t, 0.0), b["torque/target_V4"].get(t, 0.0),
                  b["torque/allocation_scale"].get(t, 1.0))
                 for t, _ in sel("torque/target_V2")]
        m = analyze(a_rec, b_rec, target_hint or tmax)
        print(f"run at {r[0]:7.1f}s target {tmax:4.1f}: " + ", ".join(f"{k} {v}" for k, v in m.items()))


# ----------------------------------------------------------------------------- main

def manual_prompt(rig, args, outdir, rows):
    """Type p6.5 / d0.39 to set the gains, Enter (or 'run') for one leancheck, q to quit."""
    kp, kd = args.start_kp, args.start_kd
    print("manual mode: p6.5 sets P, d0.39 sets D, f8 sets the gyro filter in Hz (several on one line is fine), Enter or 'run' tests, q quits")
    while True:
        try:
            line = input(f"p{kp:g} d{kd:g} f{args.start_lpf:g} (Hold {args.hold:g} %) > ").strip().lower().replace("=", "")
        except EOFError:
            return
        if line in ("q", "quit", "exit"):
            return
        mp, md = re.search(r"k?p\s*(-?\d+\.?\d*)", line), re.search(r"k?d\s*(-?\d+\.?\d*)", line)
        mf = re.search(r"f\s*(\d+\.?\d*)", line)
        if mf:
            nf = float(mf.group(1))
            if not args.lpf_min <= nf <= args.lpf_max:
                print(f"  filter must be {args.lpf_min:g}..{args.lpf_max:g} Hz; not changed")
                continue
            args.start_lpf = nf
        if mp or md:
            nkp, nkd = float(mp.group(1)) if mp else kp, float(md.group(1)) if md else kd
            if not (0 < nkp <= args.max_kp and 0.0 <= nkd <= args.max_kd):
                print(f"  out of range (kp 0..{args.max_kp:g}, kd 0..{args.max_kd:g}); not changed")
                continue
            kp, kd = nkp, nkd
            continue
        if mf:
            continue
        if line not in ("", "run", "r", "go"):
            print("  ?  p6.5 | d0.39 | f8 | run | q")
            continue
        p = dict(tkpy=kp, tkdy=kd, sglpf=args.start_lpf)
        n = len(rows) + 1
        print(f"\n[{n}] manual: kp {kp:g}  kd {kd:g}  gyro filter {p['sglpf']:g} Hz  -> leancheck {args.target:g}")
        try:
            m, fw = rig.trial(p)
        except LinkError as e:
            if not rig.link.alive:
                raise
            print(f"    refused/failed: {e}")
            rig.safe_stop()
            continue
        rows.append(dict(trial=n, stage="manual", xm=0, **p, **m, **fw))
        print(f"    cost {m['cost']:.3f}  shake-before {m['idle_sd']} deg  held {m['hold_mean']} +/- {m['hold_sd']} deg  reached {m['reach']}  overshoot {m['over']}  final err {m['final_err']} deg  "
              f"ring {m['ring']} deg  vane chatter {m['vane_hf']} deg  limited {m['sat']}  {m['flag'] or 'ok'}")
        _write_results(rows, outdir)
        wait = int(args.cooldown)
        if wait > 0:
            print(f"    resting {wait} s (motor off) ...", flush=True)
            for left in range(wait, 0, -1):
                if left % 15 == 0 or left <= 3:
                    print(f"      {left} s", flush=True)
                time.sleep(0.01 if rig.sim else 1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?", default=S.PORT)
    ap.add_argument("--target", type=float, default=S.TARGET, help="leancheck angle, deg (1..30)")
    ap.add_argument("--direction", choices=("v1", "v2", "v3", "v4"), default=S.DIRECTION,
                    help="lean toward this vane (v1/v3 use the Y gains, v2/v4 the X gains)")
    ap.add_argument("--hold", type=float, default=S.HOLD, help="Hold percent (7.25 = 1450 us)")
    ap.add_argument("--manual", action="store_true",
                    help="skip the search: type your own values (p6.5, d0.39, then Enter to run one leancheck)")
    ap.add_argument("--arm-wait", type=float, default=3.5)
    ap.add_argument("--settle", type=float, default=2.0, help="seconds at Hold before leancheck")
    ap.add_argument("--cooldown", type=float, default=8.0, help="seconds between trials")
    ap.add_argument("--method", choices=("pd", "grid"), default="pd",
                    help="pd: push P until the target is reached, then tune D (default); grid: small grid search")
    ap.add_argument("--reach", type=float, default=0.9, help="fraction of the target that counts as reached")
    ap.add_argument("--kd-base", type=float, default=0.15, help="while pushing P, kd = this * sqrt(kp)")
    ap.add_argument("--backoff", type=float, default=0.8,
                    help="after P reaches the target (or rings), also try kp * this and tune D there (1 = skip)")
    ap.add_argument("--margin", type=float, default=0.3, help="a kd change must beat the cost by this much")
    ap.add_argument("--vlim", type=float, default=S.VANE_LIMIT, help="vane angle limit sent to the stand, deg (max 45)")
    ap.add_argument("--vanehz", type=int, help="set the servo frame rate (e.g. 330) if the servos run cool and quiet")
    ap.add_argument("--ff", type=float, default=None, help="feedforward N.m/rad on the tuned axis (0 = off); not sent when omitted")
    ap.add_argument("--max-kp", type=float, default=20.0)
    ap.add_argument("--max-kd", type=float, default=3.0)
    ap.add_argument("--lpf-min", type=float, default=8.0)
    ap.add_argument("--lpf-max", type=float, default=25.0)
    ap.add_argument("--mode", choices=("autotune", "ab", "manual"), default=S.MODE, help="see tune_settings.py")
    ap.add_argument("--start-kp", type=float, default=S.START_P, help="baseline kp (default: what the stand has now)")
    ap.add_argument("--start-kd", type=float, default=S.START_D, help="baseline kd (default: what the stand has now)")
    ap.add_argument("--start-lpf", type=float, default=S.GYRO_FILTER, help="gyro filter, Hz (10 chattered least)")
    ap.add_argument("--no-level", action="store_true",
                    help="don't send 'stab level' before each trial (then the stand must already be within 5 deg)")
    ap.add_argument("--abort-lean", type=float, default=25.0, help="stop a trial past this lean, deg")
    ap.add_argument("--confirm", type=int, default=2, help="extra runs of the winner")
    ap.add_argument("--no-refine", action="store_true")
    ap.add_argument("--no-match-x", dest="match_x", action="store_false",
                    help="skip the final test that copies the best gains to the other axis")
    ap.add_argument("--out", help="output folder (default autotune_<timestamp>)")
    ap.add_argument("--sim", action="store_true", help="test against a built-in model, no hardware")
    ap.add_argument("--analyze", metavar="CSV", help="score leancheck runs in a panel CSV export and exit")
    args = ap.parse_args()

    if args.analyze:
        analyze_panel_csv(args.analyze, args.target if "--target" in sys.argv else None)
        return
    if args.mode == "ab":                  # the A/B comparison lives in ab_test.py; it reads the same settings
        import ab_test
        sys.argv = [sys.argv[0], args.port] + (["--sim", "--rest", "1"] if args.sim else [])
        return ab_test.main()
    if args.mode == "manual":
        args.manual = True
        if args.start_kp is None or "--start-kp" not in sys.argv:
            args.start_kp, args.start_kd = S.CUSTOM_P, S.CUSTOM_D
    if not 1 <= args.target <= 30:
        sys.exit("--target must be 1..30")

    outdir = args.out or "autotune_" + dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    os.makedirs(outdir, exist_ok=True)
    raw = os.path.join(outdir, "raw.log")
    try:
        link = SimLink(args.port, raw) if args.sim else Link(args.port, raw)
    except (OSError, LinkError) as e:
        sys.exit(f"cannot connect to {args.port}: {e}\nJoin the EDF-STAND Wi-Fi and check http://192.168.4.1 loads.")
    rig = Rig(link, args)

    n_trials = (14 if args.method == "pd" else 2 + 8 + 2 + (0 if args.no_refine else 3)) \
        + args.confirm + (2 if args.match_x else 0)
    print(f"""
AUTO TUNE ({'push P until the target, then tune D' if args.method == 'pd' else 'grid search'}): up to about {n_trials} spin-ups of {7 + args.arm_wait + args.settle + args.cooldown:.0f} s each (~{n_trials * (7 + args.arm_wait + args.settle + args.cooldown) / 60:.0f} min)
  lean target {args.target:g} deg toward {args.direction.upper()}, Hold {args.hold:g} %
  limits: kp <= {args.max_kp:g}, kd <= {args.max_kd:g}, gyro filter {args.lpf_min:g}..{args.lpf_max:g} Hz, vanes up to {args.vlim:g} deg
  results folder: {outdir}
Before you continue:
  * the stand is strapped down, free to lean, and upright
  * your hand is on the motor power kill the whole time
  * the fan is not spinning yet (the gyro is zeroed first)""")
    if not args.sim and input("Type GO to start: ").strip().upper() != "GO":
        link.close()
        return

    rows, state = [], {}
    try:
        rig.zero_gyro()
        print("gyro zeroed")
        cur = rig.read_params()
        print("current torque settings:", {k: v for k, v in cur.items()
                                           if k in ("tkpy", "tkdy", "tkpx", "tkdx", "tlimit", "tlinear")})
        for k in rig.orig:
            rig.orig[k] = cur.get(k, rig.orig[k])
        _, _, _, tuned, other = direction_info(args.direction)
        if cur.get("tlimit", 0) < args.vlim or cur.get("tlinear", 0) < args.vlim:
            print(f"  note: torque vane limit is {cur.get('tlimit', 0):g} deg (linear range {cur.get('tlinear', 0):g}); "
                  f"for {args.vlim:g} deg send: cfg tlinear {args.vlim:g} then cfg tlimit {args.vlim:g}")
        rig.set_vane_limits(args)
        if args.start_kp is None:
            args.start_kp = cur.get(tuned[0], 1.0)
        if args.start_kd is None:
            args.start_kd = cur.get(tuned[1], 0.5)
        if not (0 < args.start_kp <= args.max_kp and 0.0 <= args.start_kd <= args.max_kd):
            raise LinkError(f"the stand's current kp {args.start_kp:g} / kd {args.start_kd:g} are outside "
                            f"--max-kp {args.max_kp:g} / --max-kd {args.max_kd:g}; pass --start-kp/--start-kd")
        print(f"leaning toward {args.direction.upper()}: tuning {tuned[0]}/{tuned[1]}; "
              f"baseline starts from kp {args.start_kp:g}, kd {args.start_kd:g}, gyro filter {args.start_lpf:g} Hz")
        if args.manual:
            manual_prompt(rig, args, outdir, rows)
            rig.safe_stop()
            link.close()
            return
        tune(rig, args, outdir, rows, state)
    except KeyboardInterrupt:
        print("\nCtrl-C: stopping")
        rig.safe_stop()
        summarize(rows, state, args, outdir, partial=True)
        link.close()
        return
    except LinkError as e:
        print(f"\nERROR: {e}")
        rig.safe_stop()
        summarize(rows, state, args, outdir, partial=True)
        link.close()
        sys.exit(1)

    summarize(rows, state, args, outdir, partial=False)
    rig.safe_stop()
    link.close()


def summarize(rows, state, args, outdir, partial):
    ok_rows = [r for r in rows if r["flag"] != "refused"]
    print("\n=== results" + (" so far (stopped early)" if partial else "") + ", best first ===")
    for r in sorted(ok_rows, key=lambda r: r["cost"])[:12]:
        print(f"  cost {r['cost']:7.3f}  kp {r['tkpy']:<4g} kd {r['tkdy']:<5g} filter {r['sglpf']:<4g} Hz"
              f"{' xmatch' if r.get('xm') else '       '}  reach {r['reach']}  final {r['final_err']} deg  "
              f"ring {r['ring']} deg  chatter {r['vane_hf']} deg  {r['flag'] or 'ok'}  [{r['stage']}]")
    if state.get("cost") is None:
        print("\nThe baseline did not finish, so there is no recommendation yet.")
        return
    b = state["best"]
    print(f"\nBEST: kp {b['tkpy']:g}, kd {b['tkdy']:g}, gyro filter {b['sglpf']:g} Hz  (cost {state['cost']:.3f}"
          + (f", confirmed {state['confirm_cost']:.3f}" if "confirm_cost" in state else "") + ")")
    mine = [r for r in ok_rows if (r["tkpy"], r["tkdy"], r["sglpf"]) == (b["tkpy"], b["tkdy"], b["sglpf"]) and not r.get("xm")]
    best_row = min(mine, key=lambda r: r["cost"]) if mine else None
    if best_row and best_row["reach"] is not None and best_row["reach"] >= args.reach:
        print(f"\nREACHED: the best setting gets {best_row['reach'] * 100:.0f}% of the {args.target:g} deg target "
              f"(ring {best_row['ring']} deg, final error {best_row['final_err']} deg).")
    elif best_row and best_row["reach"] is not None and best_row["reach"] < 0.7:
        print(f"\nVERDICT: the best setting only moves the stand about {best_row['reach'] * 100:.0f}% of the "
              f"{args.target:g} deg asked, and a final error of {best_row['final_err']} deg is left over.\n"
              f"  Higher gain mostly made it ring instead of reaching further, so the limit is the vanes' push and the\n"
              f"  stand's stiffness, not the gains. Try a smaller --target, a higher --hold, or a softer stand.")
    if b["tkpy"] >= args.max_kp - 1e-9:
        print(f"NOTE: kp is at its ceiling ({args.max_kp:g}); raise --max-kp to push further (the firmware allows 20).")
    _, _, _, tuned, other = direction_info(args.direction)
    lines = [f"cfg {tuned[0]} {b['tkpy']:g}", f"cfg {tuned[1]} {b['tkdy']:g}", f"cfg sglpf {b['sglpf']:g}"]
    if "xm_cost" in state:
        ref = state.get("confirm_cost", state["cost"])
        bad = any(f for f in state["xm_flags"])
        good = state["xm_cost"] <= ref * 1.2 + 0.1 and not bad
        print(f"\nOther axis ({other[0]}/{other[1]}): with the same gains the cost was {state['xm_cost']:.3f} (tuned axis alone {ref:.3f}); "
              + ("fine, so matching X looks safe." if good else "not clearly better, so X is left alone."))
        if good:
            lines += [f"cfg {other[0]} {b['tkpy']:g}", f"cfg {other[1]} {b['tkdy']:g}"]
    print("\nTo use now (settings reset at reboot), send in the panel's command box, motor stopped:\n  "
          + "\n  ".join(lines) + "\nTell Claude these numbers to bake them into the firmware.")
    with open(os.path.join(outdir, "best.json"), "w") as f:
        json.dump(dict(best=b, cost=state["cost"], target=args.target, hold=args.hold, commands=lines), f, indent=2)


if __name__ == "__main__":
    main()
