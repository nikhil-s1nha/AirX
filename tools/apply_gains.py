#!/usr/bin/env python3
"""Make the gains from a commissioning run the firmware defaults.

    python3 tools/apply_gains.py commission_YYYYMMDD_HHMMSS/gains.json

Edits common/TorqueStand.h (kpx/kdx/kpy/kdy) and mkr_stand/src/main.cpp (gyro filter), then runs
tools/sync_firmware.py. Rebuild and flash afterwards. Prints what it changed; nothing is committed.
"""
import json, re, subprocess, sys, pathlib

root = pathlib.Path(__file__).resolve().parent.parent
g = json.load(open(sys.argv[1]))
h = root / "common/TorqueStand.h"
t = h.read_text()
for axis, (kp, kd) in (("x", ("kpx", "kdx")), ("y", ("kpy", "kdy"))):
    if axis in g:
        t, n = re.subn(rf"{kp}=[\d.]+f,{kd}=[\d.]+f", f"{kp}={g[axis]['kp']:g}f,{kd}={g[axis]['kd']:g}f", t, count=1)
        if n != 1:
            sys.exit(f"could not find {kp},{kd} in {h}")
        print(f"{axis.upper()}: {kp} {g[axis]['kp']:g}, {kd} {g[axis]['kd']:g}")
h.write_text(t)
m = root / "mkr_stand/src/main.cpp"
c = m.read_text()
c, n = re.subn(r"float glpf = [\d.]+f;", f"float glpf = {g['lpf']:g}f;", c, count=1)
if n != 1:
    sys.exit("could not find glpf in main.cpp")
m.write_text(c)
print(f"gyro filter {g['lpf']:g} Hz")
subprocess.check_call([sys.executable, str(root / "tools/sync_firmware.py")])
print("now rebuild, test and flash; nothing was committed")
