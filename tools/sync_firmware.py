#!/usr/bin/env python3
"""Keep Arduino/PlatformIO entrypoints and local shared headers identical."""
from pathlib import Path
import argparse

root=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('--check',action='store_true');args=p.parse_args()
pairs=[(root/'mkr_stand/src/main.cpp',root/'mkr_stand_arduino/mkr_stand_arduino.ino')]
for name in ['BoosterControl.h','TorqueStand.h','StandLeanCheck.h']:
    for folder in ['mkr_stand/src','mkr_stand_arduino']:
        pairs.append((root/'common'/name,root/folder/name))
bad=[]
for src,dst in pairs:
    if args.check:
        if not dst.exists() or src.read_bytes()!=dst.read_bytes():bad.append(str(dst.relative_to(root)))
    else:dst.write_bytes(src.read_bytes())
if bad:raise SystemExit('Out of sync: '+', '.join(bad))
print('Firmware sources and headers synchronized.' if not args.check else 'Firmware synchronization check passed.')
