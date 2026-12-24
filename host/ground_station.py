#!/usr/bin/env python3
"""AirX ground station, laptop side: the control panel and plotter over USB instead of the stand's Wi-Fi.

    python3 host/ground_station.py                 find the ground XIAO, open the panel
    python3 host/ground_station.py --log run.log   also save every line with a time stamp

Needs only Python 3 on macOS or Linux (on Windows: pip install pyserial, and give the port, e.g. COM7).
The pages come from xiao_bridge/xiao_bridge.ino, so this panel is the same as the one the stand serves.

The motor stops if the panel closes, this program ends, the laptop sleeps, USB is pulled, or the radio link drops.
"""
import argparse
import collections
import glob
import http.server
import json
import os
import re
import select
import sys
import threading
import time
import urllib.parse
import webbrowser

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PANEL_GONE_S = 0.8                      # same limit as the stand's own panel
STREAM_ONLY = ("B,", "I,", "Z,", "A,", "L,", "H,", "Q,", "G,")


def load_pages():
    src = open(os.path.join(ROOT, "xiao_bridge", "xiao_bridge.ino"), encoding="utf-8").read()
    page = lambda tag: re.search(r'R"%s\((.*?)\)%s"' % (tag, tag), src, re.S).group(1).encode()
    return page("HTML"), page("PLOT")


class Port:
    """USB serial port. Reads block for 50 ms at most; writes never block for long."""

    def __init__(self, path):
        self.path, self.ser, self.fd, self.sock = path, None, None, None
        if path.startswith("socket://"):                         # e.g. the tuner's plotter mirror
            import socket
            host, _, prt = path[len("socket://"):].partition(":")
            end = time.monotonic() + 300
            while True:                                          # the tuner opens this only after you type GO
                try:
                    self.sock = socket.create_connection((host, int(prt or 3333)), timeout=5)
                    break
                except OSError:
                    if time.monotonic() > end:
                        raise
                    print("waiting for the tuner to start its run (type GO there) ...", flush=True)
                    time.sleep(2)
            self.sock.setblocking(False)
            return
        if os.name == "nt":
            import serial
            self.ser = serial.Serial(path, 115200, timeout=0.05, write_timeout=0.2)
            return
        import fcntl
        import termios
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            fcntl.ioctl(self.fd, termios.TIOCEXCL)              # nobody else may open it meanwhile
            a = termios.tcgetattr(self.fd)
            a[0] = a[1] = a[3] = 0                               # raw
            a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            a[4] = a[5] = termios.B115200
            termios.tcsetattr(self.fd, termios.TCSANOW, a)
            termios.tcflush(self.fd, termios.TCIFLUSH)
        except Exception:
            os.close(self.fd)
            raise

    def read(self):
        if self.sock:
            if not select.select([self.sock], [], [], 0.05)[0]:
                return b""
            d = self.sock.recv(4096)
            if not d:
                raise OSError("tuner mirror closed")
            return d
        if self.ser:
            return self.ser.read(max(1, self.ser.in_waiting))
        if not select.select([self.fd], [], [], 0.05)[0]:
            return b""
        d = os.read(self.fd, 4096)
        if not d:
            raise OSError("USB port closed")
        return d

    def write(self, data):
        if self.sock:
            self.sock.sendall(data)
            return
        if self.ser:
            self.ser.write(data)
            return
        end = time.monotonic() + 0.2
        while data:
            if not select.select([], [self.fd], [], max(0, end - time.monotonic()))[1]:
                raise OSError("USB port stopped accepting data")
            data = data[os.write(self.fd, data):]

    def close(self):
        try:
            self.sock.close() if self.sock else self.ser.close() if self.ser else os.close(self.fd)
        except OSError:
            pass


def is_ground(port, wait=1.5):
    port.write(b"\ngnd\n")
    end, buf = time.monotonic() + wait, b""
    while time.monotonic() < end:
        buf += port.read()
        if b"# GND ground station" in buf:
            return True
    return False


def find_port(wanted):
    """Open the wanted port, or the first USB serial port that answers as the ground station."""
    if wanted:
        return Port(wanted)
    for path in sorted(glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/ttyACM*")):
        try:
            p = Port(path)
        except OSError:
            continue
        try:
            if is_ground(p):
                return p
        except OSError:
            pass
        p.close()
    return None


class Station:
    def __init__(self, wanted=None, log=None):
        self.wanted, self.log = wanted, log
        self.lock, self.wlock = threading.RLock(), threading.Lock()
        self.port = None
        self.events, self.next_id = collections.deque(maxlen=512), 1
        self.streams = []
        self.t = self.v = ""
        self.t_at = None
        self.m5min = None
        self.panel_at, self.panel_on = 0.0, False
        self.start = time.monotonic()

    # ---- lines in
    def event(self, s):
        with self.lock:
            self.events.append((self.next_id, s))
            self.next_id += 1
        self.stream(s)

    def stream(self, s):
        with self.lock:
            for q in self.streams:
                if len(q) < 5000:
                    q.append(s)
        if self.log:
            self.log.write("%.3f %s\n" % (time.time(), s))

    def line(self, s):
        if s.startswith("T,"):
            with self.lock:
                self.t, self.t_at = s, time.monotonic()
                p = s.split(",")
                if len(p) >= 11 and p[10].isdigit() and int(p[10]):
                    self.m5min = min(self.m5min or 1 << 30, int(p[10]))
            self.stream(s)
        elif s.startswith("V,"):
            self.v = s
            self.stream(s)
        elif s.startswith(STREAM_ONLY):
            self.stream(s)
        else:
            self.event(s)

    # ---- lines out
    def write(self, data):
        with self.wlock:
            if not self.port:
                return False
            try:
                self.port.write(data)
                return True
            except Exception:                # the reader notices the closed port and reopens it
                p, self.port = self.port, None
                p.close()
                return False

    def command(self, c):
        self.event("> " + c)
        if re.fullmatch(r"fault (on|off) (xdip|all)", c):          # the stand's XIAO answers this only on its own Wi-Fi
            self.event("# XIAO 5V DIP messages " + c.split()[1])
        if not self.write(c.encode("ascii", "ignore") + b"\n"):
            self.event("# ERR not sent, the ground station is not plugged in: " + c)

    def panel_seen(self):
        with self.lock:
            self.panel_at, self.panel_on = time.monotonic(), True

    # ---- threads
    def reader(self):
        told, buf = False, b""
        while True:
            port = self.port
            if not port:
                buf = b""
                try:
                    port = find_port(self.wanted)
                except Exception:
                    port = None
                if not port:
                    if not told:
                        self.event("# GND ERR ground station not found on USB: plug in the ground XIAO")
                        told = True
                    time.sleep(0.5)
                    continue
                self.port, told = port, False
                self.event("# GND USB connected: " + port.path)
                self.write(b"gnd\nstatus\n")
            try:
                buf += port.read()
            except Exception:
                with self.wlock:
                    if self.port is port:
                        self.port = None
                port.close()
                self.event("# GND ERR USB lost")
                continue
            *lines, buf = buf.split(b"\n")
            buf = buf[-1000:]
            for l in lines:
                s = l.decode("ascii", "ignore").strip()
                if s:
                    self.line(s)

    def heartbeat(self):
        while True:
            with self.lock:
                alive = time.monotonic() - self.panel_at < PANEL_GONE_S
                lost = self.panel_on and not alive
                if lost:
                    self.panel_on = False
            if self.panel_on and alive:
                self.write(b"hb\n")
            elif lost:
                self.write(b"\x03stop\n")
                self.event("# browser panel lost -> STOP sent (always: override does not cover it)")
            time.sleep(0.1)

    def status(self, since):
        with self.lock:
            m5, self.m5min = self.m5min or 0, None
            return {"t": self.t, "tage": int((time.monotonic() - self.t_at) * 1000) if self.t_at else -1, "tcp": False,
                    "v": self.v, "x5": 0, "x5min": 0, "m5min": m5, "xup": int((time.monotonic() - self.start) * 1000),
                    "xrst": "ground station", "ps": True, "next": self.next_id,
                    "ev": [e for e in self.events if e[0] > since][-128:]}


def make_handler(st, pages, port, sse_port):
    hosts = {"localhost:%d" % p for p in (port, sse_port)} | {"127.0.0.1:%d" % p for p in (port, sse_port)}
    origins = {"http://localhost:%d" % port, "http://127.0.0.1:%d" % port}

    class H(http.server.BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *a):
            pass

        def reply(self, code, body, kind="text/plain", extra=()):
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Frame-Options", "DENY")
            for k, v in extra:
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def trusted(self):
            """This laptop has internet, so any web page could try to reach this server. Only our own panel may."""
            if self.headers.get("Host", "") not in hosts:
                return False
            o = self.headers.get("Origin")
            if o is not None and o not in origins:
                return False
            if self.server.server_port == sse_port:                  # another port counts as another origin
                return o in origins
            return self.headers.get("Sec-Fetch-Site") == "same-origin"

        def do_POST(self):
            self.rfile.read(min(int(self.headers.get("Content-Length") or 0), 1000))
            self.do_GET()

        def do_GET(self):
            u = urllib.parse.urlsplit(self.path)
            q = urllib.parse.parse_qs(u.query)
            if self.server.server_port == sse_port:
                return self.sse() if self.trusted() else self.reply(403, b"not allowed")
            if u.path in ("/", "/plot"):
                if self.headers.get("Host", "") not in hosts:
                    return self.reply(403, b"not allowed")
                if q.get("sse") != [str(sse_port)]:
                    return self.reply(302, b"", extra=[("Location", "%s?sse=%d" % (u.path, sse_port))])
                return self.reply(200, pages[u.path == "/plot"], "text/html; charset=utf-8")
            if not u.path.startswith("/api/"):
                return self.reply(404, b"not found")
            if not self.trusted():
                return self.reply(403, b"not allowed")
            if u.path == "/api/status":
                st.panel_seen()
                since = q.get("since", ["0"])[0]
                return self.reply(200, json.dumps(st.status(int(since) if since.isdigit() else 0)).encode(), "application/json")
            if u.path == "/api/hb":
                st.panel_seen()
                return self.reply(200, b"ok")
            if u.path == "/api/cmd":
                c = re.sub(r"[^\x20-\x7e]", "", q.get("c", [""])[0]).strip()
                if not 0 < len(c) <= 60:
                    return self.reply(400, b"bad command")
                st.panel_seen()
                st.command(c)
                return self.reply(200, b"ok")
            self.reply(404, b"not found")

        def sse(self):
            lines = collections.deque()
            with st.lock:
                st.streams.append(lines)
            try:
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Access-Control-Allow-Origin", self.headers["Origin"])
                self.send_header("Connection", "close")
                self.end_headers()
                self.wfile.write(b"retry: 1000\n\n")
                quiet = time.monotonic()
                while True:
                    out = []
                    while lines:
                        out.append("data: %s\n\n" % lines.popleft())
                    if out or time.monotonic() - quiet > 2:
                        self.wfile.write("".join(out or [": ka\n\n"]).encode())
                        quiet = time.monotonic()
                    time.sleep(0.04)
            except OSError:
                pass
            finally:
                self.close_connection = True
                with st.lock:
                    st.streams[:] = [q for q in st.streams if q is not lines]

    return H


class Server(http.server.ThreadingHTTPServer):
    daemon_threads = True

    def handle_error(self, request, client_address):
        if not isinstance(sys.exc_info()[1], OSError):              # a closed browser tab is not an error
            super().handle_error(request, client_address)


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("port", nargs="?", help="serial port of the ground XIAO (default: find it)")
    a.add_argument("--http", type=int, default=8080, help="panel port (default 8080; the stream uses the next one)")
    a.add_argument("--log", help="append every line to this file, with a time stamp")
    a.add_argument("--no-browser", action="store_true")
    o = a.parse_args()
    if os.name == "nt" and not o.port:
        sys.exit("On Windows give the port, for example: python ground_station.py COM7")
    st = Station(o.port, open(o.log, "a", buffering=1) if o.log else None)
    h = make_handler(st, load_pages(), o.http, o.http + 1)
    try:
        servers = [Server(("127.0.0.1", p), h) for p in (o.http, o.http + 1)]      # this laptop only
    except OSError as e:
        sys.exit("Port %d or %d is in use (%s). Is it already running? Else try --http 8090" % (o.http, o.http + 1, e))
    for f in [st.reader, st.heartbeat] + [s.serve_forever for s in servers]:
        threading.Thread(target=f, daemon=True).start()
    url = "http://localhost:%d/" % o.http
    print("Panel: %s   Plotter: %splot   Ctrl-C stops the motor and quits." % (url, url), flush=True)
    if not o.no_browser:
        webbrowser.open(url)
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        st.write(b"\x03stop\n")
        print("STOP sent." if st.port else "Ground station not connected.")


if __name__ == "__main__":
    main()
