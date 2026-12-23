#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Summarise the MCU_EVENTS lines of a `sweepersim-bench --allwinner-r16-native --trace-mcu` run log.

    mcu_events.py LOG [--json FILE]

Reads LOG only. Prints, from the events [tick, channel, a, b] (tick at 72 MHz):
  * the number of events per channel;
  * the bumper presses (channel 9, mask bit 0 left PD8, bit 1 right PD10):
    start time, switches closed during the press, time until both are open,
    and the robot pose of the last POSE line before it;
  * for each press, the encoder edges on channels 6 (left PE9) and 7 (right
    PE11) in the second before the press and the second after its start;
  * the key presses (channel 8, mask bit 0 Start/Clean, 1 Dock/Home, 2 Spot).
"""
import argparse
import json
import re
import sys
from bisect import bisect_left

HZ = 72e6
CHANNELS = {1: "USART1 TX", 2: "USART2 TX", 3: "USART2 RX", 4: "SPI2",
            5: "IMU data-ready", 6: "PE9 left encoder", 7: "PE11 right encoder",
            8: "panel keys", 9: "bumper switches"}
BUMPERS = ["left", "right"]
KEYS = ["A Start/Clean", "B Dock/Home", "C Spot"]
POSE = re.compile(r"^POSE x=(\S+) y=(\S+) yaw=(\S+)")
EVENT = re.compile(r"\[(\d+),(\d+),(\d+),(\d+)\]")


def read(path):
    events, poses, last = [], [], 0
    with open(path, errors="replace") as f:
        for line in f:
            if line.startswith("MCU_EVENTS ["):
                for m in EVENT.finditer(line):
                    e = tuple(int(g) for g in m.groups())
                    events.append(e)
                    last = max(last, e[0])
                continue
            m = POSE.match(line)
            if m:
                try:
                    poses.append((last, [float(g) for g in m.groups()]))
                except ValueError:
                    pass
    return events, poses


def names(mask, table):
    return [n for i, n in enumerate(table) if mask >> i & 1]


def episodes(events, channel, table):
    """Spans in which the mask of `channel` is not zero."""
    out, cur, mask = [], None, 0
    for tick, ch, a, _ in events:
        if ch != channel:
            continue
        if mask == 0 and a:
            cur = {"tick": tick, "mask": a, "changes": 1}
        elif cur is not None:
            cur["mask"] |= a
            cur["changes"] += 1
        if a == 0 and cur is not None:
            cur["end"] = tick
            out.append(cur)
            cur = None
        mask = a
    if cur is not None:
        cur["end"] = None
        out.append(cur)
    return out


def span(enc, lo, hi):
    """Edges (all level changes) and rising edges per encoder channel in [lo, hi)."""
    res = {}
    for ch, name in ((6, "left"), (7, "right")):
        ticks, levels = enc[ch]
        i, j = bisect_left(ticks, lo), bisect_left(ticks, hi)
        res[name] = {"edges": j - i, "rising": sum(levels[i:j])}
    return res


def build(events, poses):
    events = sorted(events, key=lambda e: e[0])
    enc = {ch: ([e[0] for e in events if e[1] == ch], [1 if e[2] else 0 for e in events if e[1] == ch])
           for ch in (6, 7)}
    counts = {}
    for e in events:
        counts[e[1]] = counts.get(e[1], 0) + 1
    pose_ticks = [p[0] for p in poses]

    def pose_at(tick):
        i = bisect_left(pose_ticks, tick) - 1
        return poses[i][1] if i >= 0 else None

    bumpers = []
    for ep in episodes(events, 9, BUMPERS):
        t, end = ep["tick"], ep["end"]
        bumpers.append({
            "time_s": t / HZ,
            "switches": names(ep["mask"], BUMPERS),
            "duration_s": None if end is None else (end - t) / HZ,
            "changes": ep["changes"],
            "pose_before": pose_at(t),
            "encoder_before_1s": span(enc, t - HZ, t),
            "encoder_after_1s": span(enc, t, t + HZ),
        })
    keys = []
    for ep in episodes(events, 8, KEYS):
        t, end = ep["tick"], ep["end"]
        keys.append({"time_s": t / HZ, "keys": names(ep["mask"], KEYS),
                     "duration_s": None if end is None else (end - t) / HZ})
    return {
        "events": len(events),
        "channel_counts": {str(c): {"name": CHANNELS.get(c, "unknown"), "events": n}
                           for c, n in sorted(counts.items())},
        "bumper_presses": bumpers,
        "key_presses": keys,
    }


def show(r):
    out = [f"{r['events']} events"]
    for c, v in r["channel_counts"].items():
        out.append(f"  channel {c:>2} {v['name']:<20} {v['events']}")
    out.append(f"bumper presses: {len(r['bumper_presses'])}")
    for i, b in enumerate(r["bumper_presses"], 1):
        d = "not released" if b["duration_s"] is None else f"{b['duration_s']:.3f} s"
        p = "" if b["pose_before"] is None else "  pose x=%.3f y=%.3f yaw=%.3f" % tuple(b["pose_before"])
        out.append(f"  {i:>3}  t={b['time_s']:9.3f} s  {'+'.join(b['switches']):<10} held {d}{p}")
        for k in ("encoder_before_1s", "encoder_after_1s"):
            s = b[k]
            out.append(f"       {k[8:]:<10} left {s['left']['edges']} edges ({s['left']['rising']} rising)"
                       f"  right {s['right']['edges']} edges ({s['right']['rising']} rising)")
    out.append(f"key presses: {len(r['key_presses'])}")
    for k in r["key_presses"]:
        d = "not released" if k["duration_s"] is None else f"{k['duration_s']:.3f} s"
        out.append(f"  t={k['time_s']:9.3f} s  key {'+'.join(k['keys'])} held {d}")
    return "\n".join(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("log")
    ap.add_argument("--json", metavar="FILE", help="also write the result as JSON")
    args = ap.parse_args()
    events, poses = read(args.log)
    result = build(events, poses)
    print(show(result))
    if args.json:
        with open(args.json, "w") as f:
            json.dump(result, f, indent=2)
            f.write("\n")


if __name__ == "__main__":
    sys.exit(main())
