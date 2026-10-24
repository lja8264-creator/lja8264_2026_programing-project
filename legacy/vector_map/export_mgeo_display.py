#!/usr/bin/env python3
"""MGeo lane boundaries -> legacy Vector Map display CSVs.

Preserves local XYZ coordinates and source paint colors. This exports display
geometry only; it does not invent planning lanes, road rules, or localization.
"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path


def convert(source, output):
    boundaries = json.loads((source / 'lane_boundary_set.json').read_text())
    info = json.loads((source / 'global_info.json').read_text())
    points, lines, paints = [], [], []
    ids = set()
    for boundary in boundaries:
        ident = boundary['idx']
        if ident in ids:
            raise ValueError('Duplicate boundary: ' + str(ident))
        ids.add(ident)
        xyz = boundary['points']
        if len(xyz) < 2:
            continue
        if any(len(p) != 3 or not all(math.isfinite(float(v)) for v in p) for p in xyz):
            raise ValueError('Invalid XYZ: ' + str(ident))
        start_point = len(points) + 1
        start_line = len(lines) + 1
        colors = boundary.get('lane_color') or ['white']
        # Legacy CSV parser reads int8 color as a literal character, not ASCII digits.
        color = 'Y' if colors[0].lower() == 'yellow' else 'W'
        for p in xyz:
            x, y, z = map(float, p)
            points.append([len(points) + 1, 0, 0, z, y, x, 0, 0, 0, 0])
        for i in range(len(xyz) - 1):
            lid = len(lines) + 1
            lines.append([lid, start_point + i, start_point + i + 1,
                          lid - 1 if i else 0, lid + 1 if i < len(xyz) - 2 else 0])
            # Continuous source polylines are displayed as continuous geometry.
            # No artificial dash periods or road-rule meaning is added.
            paints.append([len(paints) + 1, lid, float(boundary.get('lane_width') or .15), color, 0, 0])
    if not lines:
        raise ValueError('No boundary segments')
    output.mkdir(parents=True, exist_ok=False)
    for name, header, rows in [
        ('point.csv', 'PID,B,L,H,Bx,Ly,Ref,MCODE1,MCODE2,MCODE3', points),
        ('line.csv', 'LID,BPID,FPID,BLID,FLID', lines),
        ('whiteline.csv', 'ID,LID,Width,Color,Type,LinkID', paints),
    ]:
        with (output / name).open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(header.split(','))
            writer.writerows(rows)
    manifest = {
        'purpose': 'MGeo lane boundary display, not a planning map',
        'source': str(source.resolve()), 'boundaries': len(ids), 'points': len(points),
        'segments': len(lines), 'local_origin_in_global': info.get('local_origin_in_global'),
        'coordinate_mapping': 'Ly=local X, Bx=local Y, H=local Z; frame=map',
        'boundary_sha256': hashlib.sha256((source / 'lane_boundary_set.json').read_bytes()).hexdigest(),
        'display_note': 'Original boundary polylines, continuous display; no synthesized dash geometry',
    }
    (output / 'manifest.json').write_text(json.dumps(manifest, indent=2))
    return manifest


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(convert(args.source, args.output), indent=2))
