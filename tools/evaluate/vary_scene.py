#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Create a deterministic perturbation of a scene's initial robot pose.

The copy keeps every other member. The files a scene names relative to its
own directory (`mesh`, `surface`, `soft`, `view`, `dockFile`) are named relative to the copy's
directory instead, so the copy names the same files wherever it is written.
"""
import argparse
import copy
import json
import math
import os
from pathlib import Path

# Members that name files relative to the scene file (docs/scene-format.md).
FILES = ('mesh', 'surface', 'soft', 'view', 'dockFile')


def rebase(scene, source, target):
    """The scene with its relative file members re-expressed from the
    directory of `target`; absolute ones stay. Unchanged when both files share
    a directory."""
    src, dst = Path(os.path.abspath(source)).parent, Path(os.path.abspath(target)).parent
    out = dict(scene)
    for key in FILES:
        value = scene.get(key)
        if isinstance(value, str) and value and not os.path.isabs(value) and src != dst:
            out[key] = os.path.relpath(src / value, dst)
    return out

MASK = (1 << 64) - 1

def samples(seed):
    state = seed & MASK
    while True:
        state = (state + 0x9E3779B97F4A7C15) & MASK
        z = state
        z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & MASK
        z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & MASK
        z ^= z >> 31
        yield (z >> 11) / (1 << 53)

def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('scene', type=Path)
    ap.add_argument('out', type=Path)
    ap.add_argument('--seed', type=int, required=True)
    ap.add_argument('--xy-mm', type=float, default=2)
    ap.add_argument('--yaw-deg', type=float, default=0.2)
    args = ap.parse_args()
    if args.seed < 0 or args.seed > MASK or any(not math.isfinite(x) or x < 0 for x in (args.xy_mm, args.yaw_deg)):
        ap.error('seed must be an unsigned 64-bit integer and bounds finite and nonnegative')
    raw = args.scene.read_bytes()
    original = json.loads(raw)
    pose = original['dockApproach']
    if not isinstance(pose, list) or len(pose) != 3 or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in pose):
        ap.error('dockApproach must contain three finite numbers')
    values = samples(args.seed)
    offsets = [0.0, 0.0, 0.0] if args.seed == 0 else [(2 * next(values) - 1) * b for b in (args.xy_mm / 1000, args.xy_mm / 1000, math.radians(args.yaw_deg))]
    result = rebase(copy.deepcopy(original), args.scene, args.out)
    if args.seed:
        result['dockApproach'] = [v + d for v, d in zip(pose, offsets)]
    check = copy.deepcopy(result)
    check['dockApproach'] = pose
    if check != rebase(original, args.scene, args.out):
        raise ValueError('scene fields other than dockApproach changed')
    moved = any(result.get(k) != original.get(k) for k in FILES)
    data = raw if args.seed == 0 and not moved else (json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False) + '\n').encode()
    args.out.write_bytes(data)
    print(json.dumps({'x_m': offsets[0], 'y_m': offsets[1], 'yaw_rad': offsets[2]}))

if __name__ == '__main__':
    main()
