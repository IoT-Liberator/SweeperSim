# SPDX-License-Identifier: Apache-2.0
"""Decoders for the S50 application's shared maps and the emulator log (analysis only)."""
import json, math, re, struct

GRID = 1024          # GridMap is GRID x GRID cells, one signed byte each
CELL_MM = 50         # 20 cells per metre
UNKNOWN, WALL, FREE = 0, 1, 255


POSE_PERIOD = 0.2    # robot_classes/roborock_s50/linux/mod.rs POSE_PERIOD: 4,800,000 ticks of 24 MHz
_TIMED = re.compile(rb'^(?:CORE .*? virtual=|LDS_\w+ \w+ t=|MAP t=)(\d+\.\d+)')
_POSE = re.compile(rb'^POSE x=(\S+) y=(\S+) yaw=(\S+)')


def poses(log, check=True):
    """Ground-truth POSE lines of a run log: list of (t, x, y, yaw).

    POSE lines carry no time. The emulator writes one at the first step at or
    after each multiple of 0.2 virtual seconds, once the MCU link has opened
    (robot_classes/roborock_s50/linux/mcu_steps.rs, LinuxHalf::observe), so the n-th line belongs to grid point g0 + 0.2 n.
    g0 is not 0.2: the first line appears only after the link opens (1.6 s in
    the runs so far). It is found from the lines that do carry the virtual time
    (CORE virtual=, LDS_* t=, MAP t=): a POSE line for grid point g is written
    at a time `now` with g <= now < g + 0.2, so every timed line before it says
    g > t - 0.2 and every timed line after it says g <= t. The intersection of
    these bounds over the whole log must contain exactly one grid point, else
    the assumption (no grid point skipped) is broken and this raises.
    """
    eps = 0.0015                 # times in the log have three decimals
    rows, last_t = [], None
    lo, hi = -1e18, 1e18         # bounds on g0 from all lines
    pending = []                 # POSE indices still waiting for the next timed line
    with open(log, 'rb') as f:
        for line in f:
            m = _TIMED.match(line)
            if m:
                t = float(m[1])
                for n in pending:
                    hi = min(hi, t - POSE_PERIOD * n)
                pending = []
                last_t = t
                continue
            m = _POSE.match(line)
            if m:
                n = len(rows)
                rows.append((float(m[1]), float(m[2]), float(m[3])))
                if last_t is not None:
                    lo = max(lo, last_t - POSE_PERIOD - POSE_PERIOD * n)
                pending.append(n)
    if not rows:
        return []
    k_lo = math.floor((lo + eps) / POSE_PERIOD) + 1      # g0 > lo
    k_hi = math.floor((hi + eps) / POSE_PERIOD)          # g0 <= hi
    if check and k_lo != k_hi:
        raise ValueError(f'{log}: POSE grid not unique: g0 in ({lo:.3f}, {hi:.3f}]')
    g0 = k_hi * POSE_PERIOD
    return [(round(g0 + POSE_PERIOD * n, 6), x, y, yaw) for n, (x, y, yaw) in enumerate(rows)]


def pose_at(truth, t):
    """Ground-truth pose at virtual time t, interpolated between POSE lines."""
    for a, b in zip(truth, truth[1:]):
        if a[0] <= t <= b[0]:
            w = (t - a[0]) / (b[0] - a[0])
            dyaw = math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))
            return (t, a[1] + w * (b[1] - a[1]), a[2] + w * (b[2] - a[2]), a[3] + w * dyaw)
    return truth[-1]


def map_lines(log):
    """The MAP lines of a run: list of (t, {name: (bytes, inode, hash, source)}, {busy, idle, host_us})."""
    out = []
    with open(log, 'rb') as f:
        for line in f:
            if not line.startswith(b'MAP t='):
                continue
            words = line.decode().split()
            t = float(words[1][2:])
            regions, extra = {}, {}
            for w in words[2:]:
                key, _, value = w.partition('=')
                if key in ('busy', 'idle', 'host_us'):
                    extra[key] = float(value)
                elif key in ('anchor', 'generation') or '@' not in value and not value.startswith('-:'):
                    extra[key] = value            # older lines: helper table only, or "no table"
                elif value.startswith('-:'):
                    regions[key] = (None, None, None, value[2:])
                else:
                    size, _, rest = value.partition('@')
                    inode, hsh, source = (rest.split(':', 2) + ['table'])[:3]
                    regions[key] = (int(size), int(inode), hsh, source)
            out.append((t, regions, extra))
    return out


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
