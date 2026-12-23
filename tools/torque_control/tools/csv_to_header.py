#!/usr/bin/env python3
"""Convert explicit, measured force grids to a C++ lookup model; standard library only.
CSV columns: vane,thrust_N,angle_deg,force_N. Vanes 1..4. No inferred units.
"""
import argparse
import csv
import math
from pathlib import Path

def convert(source, destination):
    groups = {i: {} for i in range(1, 5)}
    with Path(source).open(newline='') as f:
        reader = csv.DictReader(f)
        if reader.fieldnames != ['vane', 'thrust_N', 'angle_deg', 'force_N']:
            raise ValueError('Required columns, in order: vane,thrust_N,angle_deg,force_N')
        for row in reader:
            vane = int(row['vane'])
            thrust, angle, force = (float(row[k]) for k in ['thrust_N','angle_deg','force_N'])
            if vane not in groups or not all(map(math.isfinite, (thrust, angle, force))):
                raise ValueError('Invalid vane or non-finite number')
            if thrust <= 0 or abs(angle) >= 90:
                raise ValueError('Thrust must be positive and abs(angle) <90 degrees')
            key = (thrust, angle)
            if key in groups[vane]:
                raise ValueError(f'Duplicate V{vane} thrust/angle point: {key}')
            groups[vane][key] = force
    lines = ['#pragma once', '#include <BoosterControl.h>', 'namespace measured_vanes {']
    counts = {}
    def array(name, values):
        # 12 significant digits keep millinewton/radian data well below float32 rounding.
        lines.append('static const float ' + name + '[] = {' + ','.join(f'{v:.12e}f' for v in values) + '};')
    for vane, values in groups.items():
        thrusts = sorted({p[0] for p in values})
        angles = sorted({p[1] for p in values})
        if not 2 <= len(thrusts) <= 32 or not 3 <= len(angles) <= 65:
            raise ValueError(f'V{vane}: need 2..32 thrust levels and 3..65 angles')
        if 0 not in angles or angles[0] >= 0 or angles[-1] <= 0:
            raise ValueError(f'V{vane}: angle grid must include zero and both signs')
        flat = []
        for thrust in thrusts:
            if any((thrust, a) not in values for a in angles):
                raise ValueError(f'V{vane}: incomplete rectangular grid')
            row = [values[thrust, a] for a in angles]
            if abs(row[angles.index(0)]) > 1e-5:
                raise ValueError(f'V{vane}: establish aerodynamic neutral; force at 0 must be zero')
            if any(b <= a for a, b in zip(row, row[1:])):
                raise ValueError(f'V{vane}: forces must increase monotonically; exclude stall branch')
            flat.extend(row)
        array(f'angle{vane}', [math.radians(a) for a in angles])
        array(f'thrust{vane}', thrusts)
        array(f'force{vane}', flat)
        counts[vane] = len(angles), len(thrusts)
    lines += ['inline booster::Model makeModel() {', '  booster::Model m; m.method=booster::Method::Lookup;']
    for vane, (na, nt) in counts.items():
        i = vane-1
        lines += [f'  m.table[{i}].angle_rad=angle{vane}; m.table[{i}].thrust_N=thrust{vane};',
                  f'  m.table[{i}].force_N=force{vane}; m.table[{i}].angleCount={na}; m.table[{i}].thrustCount={nt};']
    lines += ['  return m;', '}', '} // namespace measured_vanes', '']
    Path(destination).write_text('\n'.join(lines))

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv_file')
    parser.add_argument('output_header')
    args = parser.parse_args()
    try:
        convert(args.csv_file, args.output_header)
    except (ValueError, KeyError) as exc:
        parser.exit(2, f'Invalid calibration: {exc}\n')
