#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Replay a duty trace into the physics alone and compare the poses.

python3 tools/diag/replay-duty.py TRACE [--scene SCENE.json] [--engine PATH]

TRACE is what `sweepersim-bench --allwinner-r16-native ... --trace-duty` wrote to stderr (the lines
DUTY_TRACE, DUTY_FIRST and S ...; other lines are ignored). The engine builds
the same scene and start state, feeds the applied duty of every span to the
physics (no MCU, no AP; spans the trace left out are zero-duty spans from the
tick gaps) and compares the pose after every span with the trace's, to the
precision the trace prints (1 um, 10 nrad). The scene must be the one the run
used; without --scene the run must have had none (as the unit tests' bench).
Exit status 0 only when every pose matches. The statement checked: the
physics' outputs are a function of the duty sequence, the scene and the model.
"""
import argparse
import subprocess
import sys
from pathlib import Path

root = Path(__file__).resolve().parents[2]
parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("trace", type=Path)
parser.add_argument("--scene", type=Path)
parser.add_argument("--engine", type=Path, default=root / "target/release/sweepersim-bench")
args = parser.parse_args()
command = [str(args.engine), "--replay-duty", str(args.trace)]
if args.scene:
    command += ["--scene", str(args.scene)]
done = subprocess.run(command, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
print(done.stdout, end="")
if done.returncode:
    print("FAIL  replay does not reproduce the trace")
    sys.exit(1)
print("PASS  every pose after every span equals the trace's")
