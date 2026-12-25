# SPDX-License-Identifier: Apache-2.0
"""Decoders for the S50 application's shared maps and a run's NDJSON file (analysis only)."""
import json, math, struct

GRID = 1024          # GridMap is GRID x GRID cells, one signed byte each
CELL_MM = 50         # 20 cells per metre
UNKNOWN, WALL, FREE = 0, 1, 255



def events(log, *kinds):
    """The events of these types in the NDJSON file of a run, in the order written.
    A line cut short by a run that died is skipped."""
    marks = [f'"type":"{kind}"' for kind in kinds]
    with open(log) as f:
        for line in f:
            if any(mark in line for mark in marks):
                try: record = json.loads(line)
                except ValueError: continue
                if record.get('type') in kinds: yield record


def run_summary(log):
    """The closing summary record of a run, or {} when the run wrote none."""
    with open(log) as f:
        for line in f:
            if line.startswith('{"record":"summary"'):
                try: return json.loads(line)
                except ValueError: break
    return {}


def pose(event):
    """(t, x, y, yaw) of a truth event."""
    p = event['truth']['pose']
    return (event['t_ns'] / 1e9, p['x'], p['y'], p['yaw'])


def poses(log):
    """Ground-truth poses of a run: list of (t, x, y, yaw)."""
    return [pose(e) for e in events(log, 'truth')]


def pose_at(truth, t):
    """Ground-truth pose at virtual time t, interpolated between samples."""
    for a, b in zip(truth, truth[1:]):
        if a[0] <= t <= b[0]:
            w = (t - a[0]) / (b[0] - a[0])
            dyaw = math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))
            return (t, a[1] + w * (b[1] - a[1]), a[2] + w * (b[2] - a[2]), a[3] + w * dyaw)
    return truth[-1]


def shared_map_info(blob):
    """Robot pose and travelled path from SharedMapInfo (millimetres, SLAM frame)."""
    valid, flag = blob[0], blob[1]
    x, y = struct.unpack_from('<hh', blob, 4)
    angle, = struct.unpack_from('<f', blob, 8)
    count, = struct.unpack_from('<I', blob, 0x18)
    path = [struct.unpack_from('<hh', blob, 0x1c + 4 * i) for i in range(min(count, 300000))]
    return {'valid': valid, 'flag': flag, 'x': x, 'y': y, 'angle': angle, 'count': count, 'path': path}


def scene(path):
    d = json.load(open(path))
    return d


def tile(sc, x, y):
    i, j = int(math.floor(x / sc['cell'])), int(math.floor(y / sc['cell']))
    if 0 <= i < sc['width'] and 0 <= j < sc['height']:
        return sc['grid'][j * sc['width'] + i]
    return '?'
