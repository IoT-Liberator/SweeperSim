#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Firmware in the loop for the wall-follow distance sensor, without Linux.
Source ./env.sh first (SWEEPERSIM_FIRMWARE), then run
python3 tools/diag/check-wall.py [--engine PATH] [--out DIR].

The robot stands or drives beside the south wall of a small room, wall on its
right. The firmware samples PA0 / ADC3 channel 0 in its PD9 = PD11 = 0 phase,
averages 20 ms, converts with its own table and reports TLV 0x40 (little
endian millimetres) on UART2. The check decodes those reports from the raw
UART2 bytes and compares them with the distance the sensor truly reads (the ray's length minus
its path inside the navigation software's 175 mm robot circle), computed here from
the reported pose and the wall plane, not from the engine's own code: within 2 mm in the 5 to 55 mm range, 55 mm with no wall in range.

If the firmware emits no TLV 0x40 (it does so only with its wall-sensor flag
set, which Linux normally does), the script says so and exits with status 2.
"""

import argparse
import csv
import json
import math
import os
import runpy
import subprocess
import sys
from pathlib import Path

src = Path(__file__).resolve().parent
_motion = runpy.run_path(str(src / "check-motion.py"))
crc8, require = _motion["crc8"], _motion["require"]

STEP = 1_440_000  # 20 ms of the 72 MHz board clock
CELL, WIDTH, HEIGHT = 0.05, 60, 30
SHELL = 0.1765  # outermost radius of the robot, m
SENSOR = (0.03918, -0.16021)  # position in the robot frame (interoperability analysis), m
LOOK = math.radians(-64.0)  # direction in the robot frame (interoperability analysis)
EDGE_RADIUS = 0.175  # navigation software's robot radius (interoperability analysis), m: the reading starts where the beam leaves it
WALL_FACE = CELL  # the south wall occupies y in [0, 0.05]
FAR_MM = 55
TOLERANCE_MM = 2.0
START = 1.2  # s after the board reported ready, before the drive command


class Wire:
    """UART2 bytes to frames to TLVs, whatever their kind."""

    def __init__(self):
        self.packet = bytearray()
        self.frames = 0

    def feed(self, tick, byte):
        if byte == 0xAA:
            require(not self.packet, "UART2 truncated frame before next sync")
        elif not self.packet:
            raise ValueError("UART2 byte without frame sync")
        self.packet.append(byte)
        if len(self.packet) < 3:
            return []
        length, extra = self.packet[1:3]
        if len(self.packet) < 3 + length + extra:
            return []
        data = self.packet[3:]
        self.packet.clear()
        if 0xF7 <= data[0] <= 0xFA:
            return []
        decoded, escaped = bytearray(), False
        for b in data:
            if escaped:
                decoded.append(0xA9 + b)
                escaped = False
            elif b == 0xA9:
                escaped = True
            else:
                decoded.append(b)
        require(len(decoded) == length + 1 and length >= 2, "UART2 payload length mismatch")
        checksum = decoded.pop()
        require(crc8(decoded) == checksum, "UART2 CRC8 mismatch")
        self.frames += 1
        out, offset = [], 0
        while offset < length:
            kind, size = decoded[offset : offset + 2]
            offset += 2
            out.append((tick, kind, bytes(decoded[offset : offset + size])))
            offset += size
        return out


def room():
    return "".join(
        "#" if i in (0, WIDTH - 1) or j in (0, HEIGHT - 1) else "."
        for j in range(HEIGHT)
        for i in range(WIDTH)
    )


def edge_mm():
    """Length of the beam's path inside the EDGE_RADIUS circle, mm."""
    ux, uy = math.cos(LOOK), math.sin(LOOK)
    along = SENSOR[0] * ux + SENSOR[1] * uy
    disc = along * along - (SENSOR[0] ** 2 + SENSOR[1] ** 2) + EDGE_RADIUS ** 2
    return (math.sqrt(disc) - along) * 1000.0


def true_mm(pose):
    """Reading the sensor should report: the ray's length to the south wall
    plane minus the edge offset, mm (at least 0), or None without a wall."""
    x, y, yaw = pose
    s, c = math.sin(yaw), math.cos(yaw)
    sy = y + s * SENSOR[0] + c * SENSOR[1]
    heading = yaw + LOOK
    down = -math.sin(heading)
    if down <= 1e-9:
        return None
    return max((sy - WALL_FACE) / down * 1000.0 - edge_mm(), 0.0)


def gap_mm(pose):
    """Clearance between the shell and the south wall, mm."""
    return (pose[1] - SHELL - WALL_FACE) * 1000.0


def run(engine, gap, yaw, speed, seconds, wall=True):
    """One cold start: returns [(tick, mm, pose, gap_mm)] for every TLV 0x40."""
    grid = room() if wall else "".join("#" if i in (0, WIDTH - 1) else "." for j in range(HEIGHT) for i in range(WIDTH))
    # The wall-less case keeps only the east and west walls, far away.
    y = WALL_FACE + SHELL + gap if wall else 1.0
    steps = int((START + seconds) * 50)
    script = (
        f"lidar {WIDTH} {HEIGHT} {CELL} 0.6 {y} {yaw} {grid}\n"
        + "step %d\n" % STEP * int(START * 50)
        + f"drive {speed} 0\n"
        + "step %d\n" % STEP * (steps - int(START * 50))
        + "quit\n"
    )
    child = subprocess.run([str(engine), "--live"], input=script, text=True, capture_output=True)
    require(child.returncode == 0, f"engine exited with status {child.returncode}")
    wire, rows, kinds = Wire(), [], {}
    pose = [0.6, y, yaw]
    for line in child.stdout.splitlines():
        state = json.loads(line)
        require(state.get("error") is None, f"engine reported {state.get('error')}")
        if state.get("lidar"):
            pose = state["lidar"]["pose"]
        for tick, channel, a, b in state["events"]:
            if channel != 2:
                continue
            for t, kind, value in wire.feed(tick, a):
                kinds[kind] = kinds.get(kind, 0) + 1
                if kind == 0x40:
                    require(len(value) == 2, "TLV 0x40 of unexpected length")
                    rows.append((t, int.from_bytes(value, "little"), list(pose), gap_mm(pose), true_mm(pose)))
    return rows, kinds


def report(name, rows, kinds):
    print(f"{name}: {len(rows)} reports of TLV 0x40; kinds on UART2: "
          + " ".join(f"{k:02X}x{n}" for k, n in sorted(kinds.items())))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--engine", type=Path, default=src.parents[1] / "target/release/sweepersim-bench")
    parser.add_argument("--out", type=Path, help="write the reports of each case to CSV files here")
    args = parser.parse_args()
    require(os.getenv("SWEEPERSIM_FIRMWARE"), "source ./env.sh or set SWEEPERSIM_FIRMWARE first")
    cases = [
        # name, gap mm, yaw, speed, seconds, wall present
        ("beside-5mm", 0.005, 0.0, 0.10, 3.0, True),
        ("beside-10mm", 0.010, 0.0, 0.10, 3.0, True),
        ("beside-20mm", 0.020, 0.0, 0.10, 3.0, True),
        ("beside-40mm", 0.040, 0.0, 0.10, 3.0, True),
        ("beside-50mm", 0.050, 0.0, 0.10, 3.0, True),
        ("no-wall", 0.0, 0.0, 0.10, 3.0, False),
        # Drifting away from the wall at a shallow angle: the true distance
        # sweeps through the whole range of the table.
        ("drift-away", 0.005, 0.04, 0.15, 10.0, True),
    ]
    failures = 0
    try:
        for name, gap, yaw, speed, seconds, wall in cases:
            rows, kinds = run(args.engine, gap, yaw, speed, seconds, wall)
            report(name, rows, kinds)
            if not rows:
                print("  no TLV 0x40: the firmware's wall-sensor flag is not set in this bench")
                sys.exit(2)
            if args.out:
                args.out.mkdir(parents=True, exist_ok=True)
                with (args.out / f"wall-{name}.csv").open("w", newline="") as f:
                    w = csv.writer(f)
                    w.writerow("tick reported_mm x y yaw gap_mm true_ray_mm".split())
                    w.writerows((t, mm, *pose, g, d if d is not None else "") for t, mm, pose, g, d in rows)
            judged = rows
            errors = []
            for t, mm, pose, g, d in judged:
                want = FAR_MM if d is None or d > FAR_MM else max(d, 5.0)  # the near code reads 5 mm
                errors.append((abs(mm - want), mm, want))
            worst = max(errors)
            values = sorted({mm for _, mm, *_ in judged})
            print(f"  {len(judged)} judged, reported {values[0]} to {values[-1]} mm "
                  f"({len(values)} distinct), worst error {worst[0]:.2f} mm "
                  f"(reported {worst[1]}, true {worst[2]:.2f})")
            if worst[0] > TOLERANCE_MM:
                print("  FAIL: outside", TOLERANCE_MM, "mm")
                failures += 1
            if name == "no-wall" and values != [FAR_MM]:
                print("  FAIL: a wall-less room must report 55 mm only")
                failures += 1
            if name == "drift-away" and not (len(values) >= 20 and values[0] <= 30 and values[-1] == FAR_MM):
                print("  FAIL: the reports do not follow the sweep from about 13 mm out to 55 mm")
                failures += 1
    except (ValueError, KeyError, OSError, TypeError) as error:
        sys.exit(f"FAIL: {error}")
    if failures:
        sys.exit(f"FAIL: {failures} case(s)")
    print("PASS  TLV 0x40 follows the true ray distance")


if __name__ == "__main__":
    main()
