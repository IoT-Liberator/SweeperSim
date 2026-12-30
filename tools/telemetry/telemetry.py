#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Read SweeperSim telemetry, one stream at a time, in simulated time."""
import argparse
import bisect
import csv
import json
import math
import struct
import sys
from contextlib import nullcontext
from decimal import Decimal, InvalidOperation, ROUND_CEILING
from pathlib import Path

HEADER = struct.Struct("<8sII")
RECORD = struct.Struct("<HHIQ")
INDEX = struct.Struct("<QQ")
FOOTER = struct.Struct("<Q8s")
HZ = 72_000_000
STREAMS = {1: "sample", 2: "imu", 3: "digital", 4: "reset", 5: "power", 6: "qmc0", 7: "qmc1"}
QMC = struct.Struct("<Q3hBBd")
# C layouts from physics_history.rs, observe/true_pose.rs and observe/latest_io.rs. Keep the
# underlying flags and distinct timestamps; in SIL live.ticks can differ.
FORMATS = {1: struct.Struct("<4I2Q24d2I4I2Q13d2I4I2Q6d2Q5d4I4H6hIQ"),
           2: struct.Struct("<6h"), 3: struct.Struct("<II"), 4: struct.Struct("<"),
           5: struct.Struct("<I18f"), 6: QMC, 7: QMC, 255: struct.Struct("<")}
IMU = "gx gy gz ax ay az".split()
# crates/engine/src/sensors/imu.rs, conversion of signed register words only.
IMU_SI = {name: ("rad_s", 0.00106591091) if name[0] == "g" else ("m_s2", 9.80665 / 16384)
          for name in IMU}
META = "abi size run epoch sequence ticks "
SAMPLE = []
for prefix, names in [
    ("physics", "roll pitch accel_x accel_y accel_z yaw_rate suspension_l suspension_r "
                "compression_l compression_r angle_l angle_r speed_l speed_r rim_l rim_r "
                "load_l load_r swivel roller bumper cap head rpm flags model"),
    ("truth", "x y yaw z roll pitch scanner_x scanner_y head rpm bin scanner_z floor_z flags bins"),
    ("live", "forward yaw_rate rim_l rim_r duty_l duty_r pulses_l pulses_r travel_mm x y yaw rpm "
             "flags bumper cliff wall cliff_fl cliff_fr cliff_sl cliff_sr raw_gx raw_gy raw_gz "
             "raw_ax raw_ay raw_az imu_hz rays"),
]:
    SAMPLE.extend(f"{prefix}.{n}" for n in (META + names).split())
DIGITAL = ("key_a key_b key_c bumper_l bumper_r encoder_l encoder_r drop_l drop_r "
           "cap bin_out seated cliff_fl cliff_fr cliff_sl cliff_sr").split()
POWER = ("pwm_l pwm_r fan_pwm main_pwm side_pwm wheel_l_a wheel_r_a fan_a main_a side_a "
         "fan_hz rail_a pack_v cell_a soc adapter_v adapter_a detector_v").split()
POWER_BITS = ("feedback currents winding pack seated rated gate pilot detector cutoff").split()
# Require these source flags. A missing reading is a blank in CSV.
POWER_VALID = [0, 0, 1, 1, 1, 2, 2, 2, 2, 2, 1, 2, 8, 8, 8, 8, 8, 256]
QMC_FIELDS = ("ap_tick raw_x raw_y raw_z address status range_code mode counts_per_ut "
              "ready overflow skipped self_test valid x_ut y_ut z_ut").split()
FIELDS = {1: SAMPLE, 2: IMU, 3: ["changed", "levels", *DIGITAL, "ir_l", "ir_t", "ir_r"], 4: [],
          5: ["flags", *POWER, *POWER_BITS], 6: QMC_FIELDS, 7: QMC_FIELDS}


def values(kind, raw):
    row = FORMATS[kind].unpack(raw)
    if kind == 3:
        levels = row[1]
        return (*row, *((levels >> n) & 1 for n in range(16)),
                *((levels >> n) & 15 for n in (16, 20, 24)))
    if kind == 5:
        flags = row[0]
        if not all(map(math.isfinite, row[1:])):
            raise ValueError("nonfinite power reading")
        readings = [v if flags & mask == mask else None for v, mask in zip(row[1:], POWER_VALID)]
        bits = [(flags >> i) & 1 if i < 4 or flags & 8 else None for i in range(len(POWER_BITS))]
        return (flags, *readings, *bits)
    if kind in (6, 7):
        ap_tick, x, y, z, address, flags, gain = row
        if not (0 < address < 128 and flags < 96 and gain > 0 and math.isfinite(gain)):
            raise ValueError("invalid QMC source, mode or gain")
        status, code, mode = flags & 7, (flags >> 3) & 3, flags >> 5
        valid = (status & 3) == 1 and mode == 1
        return (ap_tick, x, y, z, address, status, code, mode, gain,
                status & 1, (status >> 1) & 1, status >> 2, int(mode == 2), int(valid),
                *(n / gain if valid else None for n in (x, y, z)))
    return row


class Capture:
    def __init__(self, source):
        self.source = source
        header = source.read(HEADER.size)
        if len(header) < HEADER.size:
            raise ValueError("unrecognized telemetry header")
        magic, hz, rate = HEADER.unpack(header)
        if magic not in (b"RSimTLM1", b"RSimTLM2") or (hz, rate) != (HZ, 60):
            raise ValueError("unrecognized telemetry header")
        self.format = magic.decode("ascii")
        self.streams = {k: v for k, v in STREAMS.items() if k < 5 or magic == b"RSimTLM2"}
        self.size = size = source.seek(0, 2)
        source.seek(size - FOOTER.size)
        count, magic = FOOTER.unpack(source.read(FOOTER.size))
        self.verified = False
        self.index = []
        self.end = None
        if magic != b"RSimIDX1":
            return  # Interrupted capture. Recover complete records sequentially.
        self.end = size - FOOTER.size - count * INDEX.size
        if self.end < HEADER.size + RECORD.size:
            raise ValueError("impossible index length")
        source.seek(self.end)
        for _ in range(count):
            tick, offset = INDEX.unpack(source.read(INDEX.size))
            if not HEADER.size <= offset < self.end or (self.index and (
                    self.index[-1][0] // HZ >= tick // HZ or self.index[-1][1] >= offset)):
                raise ValueError("invalid index order or offset")
            self.index.append((tick, offset))

    def records(self, start=0, stop=None):
        """Use a sparse seek for CSV. A full pass also verifies every index entry."""
        self.verified = False
        source = self.source
        pos = max(0, bisect.bisect_right(self.index, (start, float("inf"))) - 1)
        source.seek(self.index[pos][1] if pos else HEADER.size)
        previous = -1
        while True:
            offset = source.tell()
            header = source.read(RECORD.size)
            if len(header) < RECORD.size:
                if self.end is None:
                    return
                raise ValueError("missing end record")
            kind, length, epoch, tick = RECORD.unpack(header)
            if (kind != 255 and kind not in self.streams) or length != FORMATS[kind].size or tick < previous:
                raise ValueError(f"invalid record at byte {offset}")
            if kind == 255:
                if self.end is not None:
                    if source.tell() != self.end or pos != len(self.index):
                        raise ValueError("end record disagrees with index")
                    self.verified = start == 0 and stop is None
                return
            if self.end is not None and tick // HZ != previous // HZ:
                if pos >= len(self.index) or self.index[pos] != (tick, offset):
                    raise ValueError(f"index disagrees with record at byte {offset}")
                pos += 1
            previous = tick
            if stop is not None and tick >= stop:
                return
            raw = source.read(length)
            if len(raw) != length:
                if self.end is None:
                    return
                raise ValueError("truncated record")
            if tick >= start:
                yield kind, epoch, tick, raw


def summary(capture):
    counts = dict.fromkeys(capture.streams.values(), 0)
    first = last = None
    sections = []
    stats = {name: dict(first_tick=None, last_tick=None, bytes=0, mean_hz=None)
             for name in capture.streams.values()}
    for kind, epoch, tick, raw in capture.records():
        if kind == 1:
            for offset, size in [(0, 232), (232, 144), (376, 184)]:
                if struct.unpack_from("<II", raw, offset) != (1, size):
                    raise ValueError(f"invalid sample layout at tick {tick}")
        if kind >= 5:
            values(kind, raw)
        name = STREAMS[kind]
        if not sections or sections[-1]["epoch"] != epoch or kind == 4:
            sections.append(dict(epoch=epoch, first_tick=tick, reset=kind == 4,
                                 counts=dict.fromkeys(capture.streams.values(), 0)))
        sections[-1]["last_tick"] = tick
        sections[-1]["counts"][name] += 1
        info = stats[name]
        if not counts[name]:
            info["first_tick"] = tick
        info["last_tick"] = tick
        info["bytes"] += RECORD.size + len(raw)
        counts[name] += 1
        if first is None:
            first = tick
        last = tick
    for name, info in stats.items():
        if counts[name] and info["last_tick"] > info["first_tick"]:
            info["mean_hz"] = (counts[name] - 1) * HZ / (info["last_tick"] - info["first_tick"])
    return dict(complete=capture.verified, counts=counts, first_tick=first, last_tick=last,
                format=capture.format, file_bytes=capture.size, streams=stats, sections=sections,
                tick_hz=HZ, sample_hz=60, index_entries=len(capture.index))


def export(capture, output, stream, channels, start, stop, pixels, imu_si=False):
    kind = next(k for k, name in STREAMS.items() if name == stream)
    fields = FIELDS[kind]
    columns = fields if channels is None else channels.split(",")
    indices = [fields.index(name) for name in columns]
    if imu_si:
        scales = [IMU_SI[name][1] for name in columns]
        columns = [f"{name}_{IMU_SI[name][0]}" for name in columns]
    write = csv.writer(output).writerow
    if pixels:
        write(["pixel", "epoch", "first_tick", "last_tick", "count",
               *(f"{name}_{label}" for name in columns for label in ("min", "max"))])
    else:
        write(["tick", "seconds", "epoch", *columns])
    key = None
    for tag, epoch, tick, raw in capture.records(start, stop):
        # A board reset can keep the same world epoch. Flush even if it
        # falls between two selected rows in the same display pixel.
        if pixels and key is not None and (tag == 4 or epoch != key[1]):
            write([*key, first, last, count, *extrema])
            key = None
        if tag != kind:
            continue
        row = values(tag, raw)
        selected = [row[i] for i in indices]
        if imu_si:
            selected = [v * scale for v, scale in zip(selected, scales)]
        if not pixels:
            write([tick, f"{tick / HZ:.9f}", epoch, *selected])
            continue
        # A reset of the world can split a single pixel into multiple rows.
        bucket = ((tick - start) * pixels // (stop - start), epoch)
        if key != bucket:
            if key is not None:
                write([*key, first, last, count, *extrema])
            key, first, count = bucket, tick, 0
            extrema = [v for v in selected for _ in range(2)]
        for i, v in enumerate(selected):
            if v is None:
                continue
            if extrema[2*i] is None:
                extrema[2*i] = extrema[2*i+1] = v
            else:
                extrema[2*i] = min(extrema[2*i], v)
                extrema[2*i+1] = max(extrema[2*i+1], v)
        last, count = tick, count + 1
    if key is not None:
        write([*key, first, last, count, *extrema])


def ticks(value):
    try:
        seconds = Decimal(value)
        if seconds.is_finite() and seconds >= 0:
            return int((seconds * HZ).to_integral_value(rounding=ROUND_CEILING))
    except InvalidOperation:
        pass
    raise argparse.ArgumentTypeError("expected nonnegative seconds")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, epilog=(
        "Default: scan all records and check the index, then report JSON counts. "
        "CSV uses the sparse index for [start, end) and retains repeated ticks. "
        "IMU columns are signed raw words. Digital columns are event levels. "
        "Power and QMC readouts require TLM2. Blanks denote unavailable readings. "
        "QMC raw words include stale and self-test reads. Only valid field readings have µT columns. "
        "An interrupted file yields complete records only and exit status 2."))
    parser.add_argument("file", type=Path, nargs="?")
    parser.add_argument("--list-channels", action="store_true", help="show CSV channels and exit")
    parser.add_argument("--stream", choices=STREAMS.values(), help="export this stream to CSV")
    parser.add_argument("--channels", help="comma-separated subset, e.g. truth.x,live.duty_l")
    parser.add_argument("--imu-si", action="store_true", help="scale IMU words to rad/s and m/s² using the v1 model")
    parser.add_argument("--start", type=ticks, default=0, metavar="SEC")
    parser.add_argument("--end", type=ticks, metavar="SEC")
    parser.add_argument("--pixels", type=int, help="min/max of each nonempty pixel, requires --end")
    parser.add_argument("--output", type=Path, help="new file, default stdout")
    args = parser.parse_args(argv)
    if args.list_channels:
        for kind, name in STREAMS.items():
            print(name, *FIELDS[kind])
        return 0
    if not args.file:
        parser.error("provide a capture")
    if args.imu_si and args.stream != "imu":
        parser.error("--imu-si requires --stream imu")
    if not args.stream and (args.start or args.end is not None or args.channels or args.pixels):
        parser.error("choose --stream for CSV export")
    if args.end is not None and args.end <= args.start:
        parser.error("--end must be greater than --start")
    if args.pixels is not None and (args.pixels < 1 or args.end is None):
        parser.error("--pixels requires a positive width and --end")
    try:
        with args.file.open("rb") as source:
            capture = Capture(source)
            if args.stream and args.stream not in capture.streams.values():
                parser.error(f"{args.stream} is unavailable in {capture.format}")
            target = args.output.open("x", newline="") if args.output else nullcontext(sys.stdout)
            with target as output:
                if args.stream:
                    export(capture, output, args.stream, args.channels, args.start, args.end,
                           args.pixels, args.imu_si)
                else:
                    print(json.dumps(summary(capture)), file=output)
            if capture.end is None:
                print("Incomplete capture. No final index, read sequentially.", file=sys.stderr)
                return 2
    except (OSError, ValueError, struct.error) as error:
        parser.error(str(error))
    return 0


if __name__ == "__main__":
    sys.exit(main())
