#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Offline S50 --live motion cross-check. Source ./env.sh first, then run
python3 tools/diag/check-motion.py [--engine PATH] [--csv PRIVATE_REPORT.csv].
The CSV covers the first drive only. A second cold start exercises the right arc.
The default report never includes raw serial traffic, firmware IDs or paths.
"""

import argparse
import csv
import json
import math
import os
from pathlib import Path
import statistics
import struct
import subprocess
import sys

STEP = 1_440_000  # 20 ms at the nominal board clock.
PROFILE = [
    ("rest", "0 0", 200),
    ("forward", "0.18 0", 100),
    ("brake", "0 0", 45),
    ("pivot", "0 0.7", 100),
    ("stop", "0 0", 40),
]
COLD_ARC = [("arc", "0.14 -0.55", 750)]
COLUMNS = ("phase step_end_tick uart_end_tick mcu_ms "
           "cmd_v cmd_w duty_l duty_r speed_l speed_r x y yaw pulse_l pulse_r "
           "mcu_wheel0 mcu_wheel1 ax ay az gx gy gz qx qy qz qw mean_counts").split()


def require(ok, message):
    if not ok:
        raise ValueError(message)


def crc8(payload):
    crc = 0
    for byte in payload:
        for bit in range(8):
            carry = (crc ^ (byte >> bit)) & 1
            crc = (crc >> 1) ^ (0x8C * carry)
    return crc


class UART2:
    """One continuous MCU -> AP byte stream, including frames crossing steps."""

    def __init__(self):
        self.packet = bytearray()
        self.contacts = []
        self.normal = self.logs = 0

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
        require(bool(data), "UART2 empty frame")
        if 0xF7 <= data[0] <= 0xFA:
            require(data[-1] == 0x5E, "UART2 malformed special record")
            self.logs += 1
            return []

        decoded = bytearray()
        escaped = False
        for b in data:
            if escaped:
                require(b in (0, 1), "UART2 invalid escape")
                decoded.append(0xA9 + b)
                escaped = False
            elif b == 0xA9:
                escaped = True
            else:
                decoded.append(b)
        require(not escaped and len(decoded) == length + 1 and length >= 2,
                "UART2 payload length mismatch")
        checksum = decoded.pop()
        require(crc8(decoded) == checksum, "UART2 CRC8 mismatch")
        self.normal += 1
        reports = []
        offset = 0
        while offset < length:
            require(offset + 2 <= length, "UART2 incomplete TLV header")
            kind, size = decoded[offset:offset + 2]
            offset += 2
            require(offset + size <= length, "UART2 incomplete TLV value")
            if kind in (0x21,0x23) and size==2:
                self.contacts.append((tick,kind,*decoded[offset:offset+2]))
            if kind == 7:
                require(size == 64, "unexpected TLV7 size")
                fields = struct.unpack_from("<10f2if4xQ", decoded, offset)
                reports.append((tick, fields[13], fields[10:12], fields[:10] + fields[12:13]))
            offset += size
        return reports


def check_report(wire, report):
    tick, ms, wheels, values = wire
    require((tick, ms, list(wheels)) == (report["tick"], report["ms"], report["wheels"]),
            "TLV7 receipt tick, MCU time or wheel counters disagree")
    require(len(report["values"]) == len(values), "TLV7 value count mismatch")
    for index, (raw, value) in enumerate(zip(values, report["values"])):
        # JSON numbers are shortest round-trip decimal strings for Rust f32.
        if math.isfinite(raw):
            ok = value is not None and struct.unpack("<f", struct.pack("<f", value))[0] == raw
        else:
            ok = value is None
        require(ok, f"TLV7 value {index} disagrees at MCU time {ms} ms")


class Signals:
    """Count encoder and DRDY rising edges and independently unpack Bosch bursts."""

    def __init__(self):
        self.level = [0, 0, 0]
        self.rises = [0, 0, 0]
        self.spi = []
        self.samples = 0
        self.last = None

    def feed(self, channel, a, b):
        if channel in (5, 6, 7):
            i = channel - 5
            require(a in (0, 1) and a != self.level[i], f"invalid transition on channel {channel}")
            self.level[i] = a
            self.rises[i] += a
            return
        if channel != 4 or not self.rises[0]:
            return
        # After DRDY, the OEM driver polls status, then reads gyro and
        # accelerometer in separate six-byte register bursts.
        if not self.spi and a != 0x8C:
            return
        self.spi.append((a, b))
        if len(self.spi) == 14:
            require([v[0] for v in self.spi] == [0x8C] + [0] * 6 + [0x92] + [0] * 6,
                    "unexpected Bosch data read on SPI2")
            raw = bytes(v[1] for v in self.spi[1:7] + self.spi[8:14])
            self.last = struct.unpack("<6h", raw)
            self.spi.clear()
            self.samples += 1

    def check(self, state):
        motion = state["motion"]
        require(self.rises[1:] == motion["pulses"], "encoder edges disagree with world pulses")
        require(self.rises[0] == state["edges"], "DRDY edges disagree with EXTI15")
        in_flight = len(self.spi) - int(bool(self.spi)) - int(len(self.spi) >= 8)
        require(self.samples * 12 + in_flight == state["dataBytes"], "missing SPI2 data bytes")
        if self.last is not None and self.samples == self.rises[0]:
            for raw, value, scale in zip(self.last, motion["imuG"] + motion["imuA"],
                                         [0.00106591091] * 3 + [9.80665 / 16384] * 3):
                expected = max(-32768, min(32767, value / scale))
                require(abs(raw - expected) <= 0.500001, "SPI2 sample differs from quantized IMU")


def validate_phase(name, start, end, rows, previous_wheels):
    require(rows, f"{name}: no complete UART2 TLV7 reports")
    pose = [b - a for a, b in zip(start["pose"], end["pose"])]
    # Compare consecutive report boundaries. Signed MCU deltas can differ
    # from unsigned optical edges, particularly while coasting after a stop.
    signed = [b - a for a, b in zip(previous_wheels or rows[0][2], rows[-1][2])]
    pulse = [b - a for a, b in zip(start["pulses"], end["pulses"])]
    gz = statistics.median(r[3][5] for r in rows)
    if name in ("forward", "pivot"):
        signs = (1, 1) if name == "forward" else (-1, 1)
        require(all(count > 0 for count in pulse), f"{name}: missing wheel activity")
        for pair in (signed, end["wheels"]):
            require(all(x * sign > 0 for x, sign in zip(pair, signs)),
                    f"{name}: unexpected wheel direction")
        if name == "forward":
            require(pose[0] > 0, "forward: missing positive X displacement")
        else:
            require(pose[2] > 0 and gz > 0, "pivot: yaw or measured gyro Z did not increase")
    elif name in ("brake", "stop"):
        require(all(abs(b) < abs(a) for a, b in zip(start["wheels"], end["wheels"])),
                f"{name}: wheels failed to slow down")
    print(f"{name:7} TLV7={len(rows):3}  pulses={pulse}  ΔOEM={signed}  "
          f"Δx={pose[0]:+.3f} m  Δyaw={pose[2]:+.3f} rad  median gz={gz:+.3f} rad/s")


def check_arc(rows, motion, ticks, ready_tick):
    require(ready_tick is not None and len(rows) > 50, "arc: insufficient MCU telemetry")
    # Require coverage to the actual end, not just 20 ms spacing in an
    # initially valid prefix. The ready flag is sampled at step boundaries.
    last_tick, last_ms, counters, values = rows[-1]
    age = ticks - last_tick
    require(0 <= age < STEP, "arc: UART2 telemetry stopped before the last step")
    elapsed_ms = (ticks - ready_tick) * 20 // STEP
    require(abs(elapsed_ms - last_ms) <= 20, "arc: stale MCU time")
    expected = 1 + (elapsed_ms - rows[0][1]) // 20
    require(abs(len(rows) - expected) <= 1, "arc: missing MCU reports after startup")

    # The outer (left) wheel is faster on a clockwise arc. Use one second
    # of signed OEM counts so the initial acceleration is outside the window.
    left, right = [a - b for a, b in zip(counters, rows[-51][2])]
    vl, vr = motion["wheels"]
    require(left > right > 0 and vl > vr > 0, "arc: wheel direction or order mismatch")
    v, omega = motion["command"]
    half_track = 0.239 / 2
    target = (v - omega * half_track) / (v + omega * half_track)
    # Each counter delta can differ by one pulse due to encoder phase.
    require(abs(left - right * target) <= 1 + target, "arc: wheel ratio mismatch")
    gz = statistics.median(r[3][5] for r in rows[-50:])
    require(gz < 0 and values[5] < 0 and motion["imuG"][2] < 0,
            "arc: expected negative angular speed")
    print(f"arc     TLV7={len(rows)}  last MCU={last_ms} ms  age={age * 20 / STEP:.2f} ms  "
          f"ΔOEM/1s=[{left}, {right}]  L/R={left / right:.3f}  median gz={gz:+.3f} rad/s")


def run(engine, profile, csv_path=None):
    require(os.getenv("SWEEPERSIM_FIRMWARE"), "source ./env.sh or set SWEEPERSIM_FIRMWARE first")
    commands = "".join(f"drive {args}\n" + f"step {STEP}\n" * count
                       for _, args, count in profile) + "quit\n"
    child = subprocess.run([str(engine), "--live"], input=commands, capture_output=True, text=True)
    require(child.returncode == 0, f"engine exited with status {child.returncode}")
    lines = iter(child.stdout.splitlines())
    uart, signals = UART2(), Signals()
    ticks, total, last_ms, previous_wheels = 0, 0, None, None
    csv_rows = []
    ready_tick = None
    for name, args, count in profile:
        rows = []
        for step in range(count + 1):
            state = json.loads(next(lines))
            require(state.get("error") is None, f"{name} step {step}: engine reported an error")
            if step:
                ticks += STEP
            require(state["ticks"] == ticks, f"{name} step {step}: incorrect board time")
            if ready_tick is None and state["ready"]:
                ready_tick = ticks
            m = state["motion"]
            if not step:
                start = m
                require(m["command"] == list(map(float, args.split())), "drive command mismatch")
            decoded = []
            for tick, channel, a, b in state["events"]:
                if channel == 2:
                    decoded.extend(uart.feed(tick, a))
                else:
                    signals.feed(channel, a, b)
            signals.check(state)
            require(len(decoded) == len(m["reports"]), "UART2 and reports differ in length")
            for wire, report in zip(decoded, m["reports"]):
                check_report(wire, report)
                tick, ms, wheels, values = wire
                require(last_ms is None or ms - last_ms == 20, "gap in 20 ms MCU reports")
                last_ms = ms
                total += 1
                rows.append(wire)
                if csv_path:
                    csv_rows.append([name, ticks, tick, ms, *m["command"], *m["duty"],
                                     *m["wheels"], *m["pose"], *m["pulses"], *wheels, *values])
            require(total == m["received"], "cumulative TLV7 count mismatch")
        if name == "arc":
            check_arc(rows, m, ticks, ready_tick)
        else:
            validate_phase(name, start, m, rows, previous_wheels)
        previous_wheels = rows[-1][2]
    require(next(lines, None) is None, "unexpected extra output from --live")
    require(signals.samples == signals.rises[0] > 0, "missing or incomplete Bosch burst")
    if csv_path:
        with csv_path.open("x", newline="", encoding="utf-8") as file:
            output = csv.writer(file)
            output.writerow(COLUMNS)
            output.writerows(csv_rows)
    print(f"PASS  CRC8={uart.normal} frames  TLV7={total} matched  "
          f"DRDY/SPI2={signals.samples} samples  encoder edges={signals.rises[1:]}  "
          f"UART2 partial tail={len(uart.packet)} bytes")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--engine", type=Path,
                        default=Path(__file__).resolve().parents[2] / "target/release/sweepersim-bench")
    parser.add_argument("--csv", type=Path, help="write one row per TLV7 to a new local file")
    args = parser.parse_args()
    try:
        run(args.engine, PROFILE, args.csv)
        run(args.engine, COLD_ARC)
    except StopIteration:
        sys.exit("FAIL: missing --live response")
    except (ValueError, KeyError, OSError, TypeError, struct.error) as error:
        sys.exit(f"FAIL: {error}")


if __name__ == "__main__":
    main()
