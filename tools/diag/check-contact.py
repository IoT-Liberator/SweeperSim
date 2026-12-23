#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Compare physical changes against raw MCU wire traffic, without Linux.
python3 tools/diag/check-contact.py [ENGINE] [--scene FILE] [--out DIR]: the scene
defaults to $SWEEPERSIM_V6_SCENE and must carry the wall and stairs probe poses and
the step edge; the impact CSVs go to DIR, by default target/checks next to
tools/. The scene runs as the engine reads it, its mesh included: the
checks are of physical outcomes (the bumper at the wall, the stop before the
step), which hold whether the grid or the mesh gives the geometry."""

import argparse, csv, json, math, os, runpy, subprocess
from pathlib import Path

src = Path(__file__).resolve().parent
decoder = runpy.run_path(str(src / "check-motion.py"))["UART2"]
geometry = runpy.run_path(str(src / "scene_geometry.py"))["words"]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("engine", nargs="?", default="target/release/sweepersim-bench")
parser.add_argument("--scene", type=Path, default=os.environ.get("SWEEPERSIM_V6_SCENE"))
parser.add_argument("--out", type=Path, default=src.parents[1] / "target/checks")
args = parser.parse_args()
args.out.mkdir(parents=True, exist_ok=True)
if args.scene is None:
    parser.error("give --scene or set SWEEPERSIM_V6_SCENE")
scene = json.loads(args.scene.read_text())
engine = args.engine


def probe(key, side=0):
    at = scene[key].copy()
    at[2] += side
    params = [
        scene["width"],
        scene["height"],
        scene["cell"],
        *at,
        scene["grid"],
        *scene["drop"],
    ]
    wire = decoder()
    script = (
        "lidar "
        + " ".join(map(str, params))
        + geometry(args.scene, scene)
        + "\ndrive 0.18 0\n"
        + "step 1440000\n" * 350
        + "quit\n"
    )
    result = subprocess.run(
        [engine, "--live"], input=script, text=True, capture_output=True, check=True
    )
    data = []
    events = []
    reports = []
    motion = []
    for line in result.stdout.splitlines():
        s = json.loads(line)
        assert s["error"] is None
        m = s["motion"]
        io = s["sensors"]
        for t, ch, a, b in s["events"]:
            if ch == 2:
                reports.extend(wire.feed(t, a))
        events.extend(
            (e["tick"], e["text"]) for e in io["changes"] if e["tick"] > 4 * 72000000
        )
        data.append(
            [
                s["ticks"] / 72000,
                *s["lidar"]["pose"],
                io["bumper"],
                io["cliff"],
                *io["mm"],
                *m["duty"],
                *m["wheels"],
                *m["command"],
            ]
        )
        motion.append((m["pulses"], m["pitch"]))
    assert len(reports) == 222 and all(
        y[1] - x[1] == 20 for x, y in zip(reports, reports[1:])
    )
    name = key if not side else ("left" if side < 0 else "right")
    with (args.out / ("impact-" + name + ".csv")).open("w") as f:
        writer = csv.writer(f)
        writer.writerow(
            "ms x y yaw bumper_mask missing_mask mm_l mm_r pwm_l pwm_r speed_l speed_r v_req w_req".split()
        )
        writer.writerows(data)
    assert all(r[-2] == 0.18 for r in data[2:])
    assert all(abs(v) > 0.15 for v in data[251][10:12])
    print(name, "TLV7", len(reports))
    for tick, msg in events[:22]:
        print(f"  {tick / 72000:9.3f} ms  {msg}")
    if key == "stairs":
        assert any(k == 35 and (a, b) == (0, 17) for _, k, a, b in wire.contacts)
        assert any("NEED BRAKE" in msg for _, msg in events)
        assert all(not r[4] for r in data)
        assert data[-1][5] == 3 and all(abs(v) < 0.001 for v in data[-1][8:12])
        assert all(r[1] > scene["drop"][0] for r in data)
        print(
            f"  stopped axle {(data[-1][1] - scene['drop'][0]) * 1000:.2f} mm before edge"
        )
    else:
        expected = (1, 1) if side == 0 else ((0, 1) if side > 0 else (1, 0))
        assert any(k == 33 and (a, b) == expected for _, k, a, b in wire.contacts)
        assert all(not r[5] for r in data)
        assert max(max(r[6:8]) for r in data) > 4.99
        if not side:
            # With the bumper held, M4.0.0 enters PID STATE_STOP and keeps
            # the bridges off. The stalled wheels give no encoder edges.
            assert all(v == 0 for r in data[270:] for v in r[8:10])
            assert all(abs(v) < 0.001 for v in data[-1][10:12])
            # Hard stop after the 9 mm of bumper travel in robots/s50/robot.sdf.
            assert s["contact"] and data[-1][1] <= 14.382501
            impact(data, motion)
    print("  PASS raw CRC8, GPIO/ADC and wheel response")


def impact(data, motion):
    """Per 20 ms step around the head-on impact: shell, switches, PWM, rim
    speeds, encoder pulses, axle; then the residual motion at rest."""
    touch = next(i for i, r in enumerate(data) if max(r[6:8]) > 0)
    stop = next(i for i in range(touch, len(data)) if data[i][8:10] == [0.0, 0.0])
    print("      ms   shell L/R mm  pins   PWM L/R      rim L/R mm/s   pulses      axle x m   pitch")
    for i in range(touch - 2, min(stop + 10, len(data))):
        r, (pulses, pitch) = data[i], motion[i]
        print(f"  {r[0]:7.0f} {r[6]:6.3f} {r[7]:6.3f}  {r[4]:>3}  {r[8]:+.3f} {r[9]:+.3f}"
              f"  {r[10] * 1e3:+7.2f} {r[11] * 1e3:+7.2f}  {pulses[0]:4} {pulses[1]:4}"
              f"  {r[1]:.6f}  {math.degrees(pitch):+.3f}°")
    # One second after the bridges went off, over 100 ms.
    a, b = data[stop + 50], data[stop + 55]
    linear = math.hypot(b[1] - a[1], b[2] - a[2]) / 0.1
    angular = abs(b[3] - a[3]) / 0.1
    print(f"  1 s after PWM 0: linear {linear:.1e} m/s, angular {angular:.1e} rad/s,"
          f" pulses {motion[stop + 55][0]} (at PWM 0: {motion[stop][0]})")
    # At rest: no creep, no turn. A pulse is 0.84 mm.
    assert linear < 1e-6 and angular < 1e-5


probe("stairs")
probe("wall")
probe("wall", 0.24)
probe("wall", -0.24)
