#!/usr/bin/env python3
"""Write a servo calibration (and port map) into the MKR firmware's VANE-CAL block.

usage:  python3 tools/vcal_apply.py 'VCAL {"ref":45,"z":[...],"p":[...],"m":[...]}'
        (the line the panel shows after "Calibrate servos"; the leading "# VCAL" is optional)
Patches mkr_stand/src/main.cpp and mkr_stand_arduino/mkr_stand_arduino.ino; then reflash the MKR.
"""
import json, re, sys, pathlib

root = pathlib.Path(__file__).resolve().parent.parent
txt = " ".join(sys.argv[1:]) or sys.stdin.read()
j = json.loads(txt[txt.index("{"): txt.rindex("}") + 1])
if j.get("ref") != 45 or any(len(j[k]) != 4 for k in "zpm"):
    sys.exit("not a VCAL line (need ref 45 and four z/p/m values)")
for i in range(4):
    z, p, m = j["z"][i], j["p"][i], j["m"][i]
    if not all(500 <= v <= 2500 for v in (z, p, m)) or (p - z) * (m - z) >= 0:
        sys.exit(f"V{i+1}: values look wrong (z {z}, +45 {p}, -45 {m})")
pins = ["D4", "D5", "D2", "D3"]
port = j.get("port", pins)
if sorted(port) != sorted(pins):
    sys.exit(f"port list must use each of D2..D5 once: {port}")
prow = ", ".join(str(pins.index(x)) for x in port)
pblock = ("// VANE-PORT-BEGIN  output channel per vane: 0 = D4, 1 = D5, 2 = D2, 3 = D3\n"
          "static const uint8_t VANE_PORT_DEFAULT[4] = {" + prow + "};\n// VANE-PORT-END")
rows = ", ".join("{%d, %d, %d}" % (j["z"][i], j["p"][i], j["m"][i]) for i in range(4))
block = ("// VANE-CAL-BEGIN  (paste the `# VCAL {...}` numbers here and reflash)\n"
         "static const VaneCal VANE_CAL_DEFAULT[4] = {\n  " + rows + ",\n};\n// VANE-CAL-END")
for f in ("mkr_stand/src/main.cpp", "mkr_stand_arduino/mkr_stand_arduino.ino"):
    path = root / f
    s = path.read_text(encoding="utf-8")
    s2, n = re.subn(r"// VANE-CAL-BEGIN.*?// VANE-CAL-END", block, s, flags=re.S)
    if n != 1: sys.exit(f"{f}: VANE-CAL block not found")
    s2, n = re.subn(r"// VANE-PORT-BEGIN.*?// VANE-PORT-END", pblock, s2, flags=re.S)
    if n != 1: sys.exit(f"{f}: VANE-PORT block not found")
    path.write_text(s2, encoding="utf-8")
    print("updated", f)
for i in range(4):
    z, p, m = j["z"][i], j["p"][i], j["m"][i]
    print(f"  V{i+1} on {port[i]}: 0 -> {z} us, +45 -> {p} us ({(p-z)/45:+.2f} us/deg), -45 -> {m} us ({(z-m)/45:+.2f} us/deg)")
