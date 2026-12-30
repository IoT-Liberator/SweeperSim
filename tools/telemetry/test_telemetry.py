# SPDX-License-Identifier: Apache-2.0
"""Synthetic captures only. Run python3 -B tools/telemetry/test_telemetry.py."""
import contextlib
import csv
import io
import json
import os
import random
import struct
import time
import tracemalloc
import unittest
from unittest.mock import patch

if __package__:
    from . import telemetry as t
else:
    import telemetry as t


def capture(*events, magic=b"RSimTLM1"):
    data = bytearray(struct.pack("<8sII", magic, 72_000_000, 60))
    index = {}
    tick = epoch = 0
    for tick, kind, epoch, payload in events:
        index.setdefault(tick // 72_000_000, (tick, len(data)))
        data.extend(struct.pack("<HHIQ", kind, len(payload), epoch, tick))
        data.extend(payload)
    data.extend(struct.pack("<HHIQ", 255, 0, epoch, tick))
    for pair in index.values():
        data.extend(struct.pack("<QQ", *pair))
    data.extend(struct.pack("<Q8s", len(index), b"RSimIDX1"))
    return data


def imu(gx):
    return struct.pack("<6h", gx, -2, 3, 4, 5, -6)


def rows(data, stream, channels=None, start=0, stop=None, pixels=None):
    out = io.StringIO()
    t.export(t.Capture(io.BytesIO(data)), out, stream, channels, start, stop, pixels)
    return list(csv.DictReader(io.StringIO(out.getvalue())))


class TestReader(unittest.TestCase):
    def test_abi_columns(self):
        row = bytearray(560)
        for offset, size in [(0, 232), (232, 144), (376, 184)]:
            struct.pack_into("<4IQQ", row, offset, 1, size, 1, 0, 1, 20)
        struct.pack_into("<d", row, 160, -11.5)
        struct.pack_into("<d", row, 232 + 48, 1.25)
        struct.pack_into("<Q", row, 376 + 80, 2**55 + 1)
        struct.pack_into("<h", row, 376 + 164, -32768)
        struct.pack_into("<IQ", row, 376 + 172, 100, 361)
        data = capture((20, 1, 0, row), (20, 2, 0, imu(42)), (20, 4, 0, b""))
        summary = t.summary(t.Capture(io.BytesIO(data)))
        self.assertTrue(summary["complete"])
        self.assertEqual(summary["counts"], dict(sample=1, imu=1, digital=0, reset=1))
        sample, = rows(data, "sample")
        self.assertEqual([sample[k] for k in ("physics.load_l", "truth.yaw", "live.pulses_l",
                                             "live.raw_gz", "live.imu_hz", "live.rays")],
                         ["-11.5", "1.25", str(2**55 + 1), "-32768", "100", "361"])
        self.assertEqual(rows(data, "reset")[0]["tick"], "20")

    def test_sparse_seek_skips_earlier_records_and_excludes_end(self):
        data = capture((0, 2, 0, imu(1)), (4*t.HZ, 2, 0, imu(7)), (5*t.HZ, 2, 0, imu(8)))
        source = io.BytesIO(data)
        reader = t.Capture(source)
        with patch.object(source, "seek", wraps=source.seek) as seek:
            selected = list(reader.records(4*t.HZ, 5*t.HZ))
            seek.assert_called_once_with(16 + 16 + 12)
        self.assertEqual(selected, [(2, 0, 4*t.HZ, imu(7))])
        self.assertFalse(reader.verified)
        self.assertEqual(t.ticks("0.000000014"), 2)

    def test_pixels_preserve_peaks_and_separate_epochs(self):
        data = capture((1, 2, 0, imu(-2)), (1, 2, 0, imu(99)), (2, 2, 0, imu(11)),
                       (3, 2, 1, imu(3)), (5, 2, 1, imu(-1)))
        output = rows(data, "imu", "gx,az", 0, 10, 2)
        self.assertEqual([(r["pixel"], r["epoch"], r["count"], r["gx_min"], r["gx_max"])
                          for r in output],
                         [("0", "0", "3", "-2", "99"), ("0", "1", "1", "3", "3"),
                          ("1", "1", "1", "-1", "-1")])
        self.assertEqual(output[0]["az_max"], "-6")

    def test_digital_bits(self):
        data = capture((3, 3, 0, struct.pack("<II", 7, 0x2310A00)))
        row, = rows(data, "digital", "changed,cap,seated,ir_l,ir_t,ir_r")
        self.assertEqual(list(row.values())[-6:], ["7", "1", "1", "1", "3", "2"])

    def test_power_requires_v2_and_respects_validity_including_pixels(self):
        def power(flags, detector):
            return struct.pack("<I18f", flags, -.5, .25, .6, .7, .8, -.3, .4, .5, .6, .7,
                               1080., 2.2, 15.3, -.55, .85, 0., 0., detector)
        first = (0, 5, 0, power(0, 0.))
        pilot = (10, 5, 0, power(1+2+4+8+16+128+256, 4.2))
        with self.assertRaises(ValueError):
            t.summary(t.Capture(io.BytesIO(capture(first))))
        data = capture(first, pilot, magic=b"RSimTLM2")
        summary = t.summary(t.Capture(io.BytesIO(data)))
        self.assertEqual(summary["format"], "RSimTLM2")
        self.assertEqual(summary["streams"]["power"]["bytes"], 184)
        missing, valid = rows(data, "power")
        self.assertEqual(missing["pwm_l"], "-0.5")
        self.assertEqual([missing[k] for k in ("fan_pwm", "wheel_l_a", "seated", "pilot", "adapter_v")],
                         ["", "", "", "", ""])
        self.assertAlmostEqual(float(valid["wheel_l_a"]), -.3)
        self.assertAlmostEqual(float(valid["cell_a"]), -.55)
        self.assertEqual([valid[k] for k in ("winding", "seated", "pilot", "rated", "adapter_v")],
                         ["1", "1", "1", "0", "0.0"])
        result, = rows(data, "power", "detector_v", 0, 11, 1)
        self.assertAlmostEqual(float(result["detector_v_min"]), 4.2, places=5)
        invalid = capture((0, 5, 0, power(256, float("nan"))), magic=b"RSimTLM2")
        with self.assertRaises(ValueError):
            t.summary(t.Capture(io.BytesIO(invalid)))

    def test_qmc_read_sources_stale_overflow_selftest_and_scales(self):
        def qmc(chip, status=1, mode=1, gain=25., x=-125):
            return struct.pack("<Q3hBBd", (1 << 32) + 99, x, 500, -32768,
                               chip, status | 1 << 3 | mode << 5, gain)
        first = (0, 6, 0, qmc(44, status=5))
        with self.assertRaises(ValueError):
            t.summary(t.Capture(io.BytesIO(capture(first))))
        data = capture(first, (0, 7, 0, qmc(45, gain=100., x=200)),
                       (1, 6, 0, qmc(44, status=0)), (2, 6, 0, qmc(44, status=3)),
                       (3, 6, 0, qmc(44, mode=2)), magic=b"RSimTLM2")
        stat = t.summary(t.Capture(io.BytesIO(data)))
        self.assertEqual(stat["streams"]["qmc0"]["bytes"], 160)
        self.assertEqual(stat["counts"]["qmc1"], 1)
        a, stale, overflow, test = rows(data, "qmc0")
        self.assertEqual([a[k] for k in ("ap_tick", "address", "range_code", "skipped", "valid",
                                         "raw_z", "x_ut", "y_ut")],
                         ["4294967395", "44", "1", "1", "1", "-32768", "-5.0", "20.0"])
        self.assertEqual([stale["ready"], overflow["overflow"], test["self_test"]], ["0","1","1"])
        for r in (stale, overflow, test):
            self.assertEqual([r["raw_x"], r["valid"], r["x_ut"]], ["-125", "0", ""])
        b, = rows(data, "qmc1", "x_ut", 0, 11, 1)
        self.assertEqual(b["x_ut_min"], "2.0")
        with self.assertRaises(ValueError):
            t.summary(t.Capture(io.BytesIO(capture((0, 6, 0, qmc(44, gain=0.)), magic=b"RSimTLM2"))))

    def test_same_epoch_reset_separates_pixels_and_counts(self):
        data = capture((0, 2, 0, imu(4)), (0, 4, 0, b""), (0, 2, 0, imu(-5)),
                       (t.HZ, 2, 1, imu(6)))
        output = rows(data, "imu", "gx", 0, 2*t.HZ, 1)
        self.assertEqual([r["gx_min"] for r in output], ["4", "-5", "6"])
        stats = t.summary(t.Capture(io.BytesIO(data)))
        self.assertEqual(stats["file_bytes"], len(data))
        self.assertEqual(stats["streams"]["imu"]["bytes"], 3 * 28)
        self.assertEqual(stats["streams"]["imu"]["mean_hz"], 2)
        self.assertIsNone(stats["streams"]["reset"]["mean_hz"])
        self.assertEqual([(s["epoch"], s["reset"], s["counts"]["imu"]) for s in stats["sections"]],
                         [(0, False, 1), (0, True, 1), (1, False, 1)])

    def test_imu_words_and_model_scales(self):
        data = capture((42, 2, 0, struct.pack("<6h", -1024, 0, 0, 0, 0, 16384)))
        out = io.StringIO()
        t.export(t.Capture(io.BytesIO(data)), out, "imu", "az,gx", 0, 43, 1, imu_si=True)
        row, = csv.DictReader(io.StringIO(out.getvalue()))
        self.assertAlmostEqual(float(row["gx_rad_s_min"]), -1.09149277)
        self.assertAlmostEqual(float(row["az_m_s2_max"]), 9.80665)
        self.assertEqual(rows(data, "imu", "gx")[0]["gx"], "-1024")

    def test_interruption_reports_only_whole_records(self):
        data = capture((0, 2, 0, imu(7)), (17, 2, 0, imu(8)))[:16+28+20]
        out = io.StringIO()
        with patch.object(t.Path, "open", return_value=io.BytesIO(data)), \
                contextlib.redirect_stdout(out), contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(t.main(["example.tlm"]), 2)
        summary = json.loads(out.getvalue())
        self.assertFalse(summary["complete"])
        self.assertEqual(summary["counts"]["imu"], 1)
        self.assertEqual(rows(data, "imu")[0]["gx"], "7")

    def test_bad_index_and_malformed_records(self):
        for offset, fmt, value in [(-32, "<Q", 99), (18, "<H", 8), (16, "<H", 42), (52, "<Q", 0)]:
            data = capture((1, 2, 0, imu(1)), (2, 2, 0, imu(2)))
            struct.pack_into(fmt, data, offset, value)
            with self.assertRaises(ValueError):
                t.summary(t.Capture(io.BytesIO(data)))


class TestChangedCaptures(unittest.TestCase):
    def test_a_changed_capture_is_refused_or_read(self):
        """Cut, flipped, overwritten and doubled, from a fixed seed. A capture
        is refused with ValueError and never takes much memory.
        SWEEPERSIM_FUZZ_SECONDS=N goes on for that long."""
        good = [bytes(capture((1, 2, 0, imu(1)), (2, 3, 0, struct.pack("<I", 5)), (t.HZ, 4, 1, b""),
                              (3 * t.HZ, 2, 1, imu(2)), magic=magic)) for magic in (b"RSimTLM1", b"RSimTLM2")]
        numbers = [0, 1, 255, 0xffff, 2**31, 2**32 - 1, 2**63, 2**64 - 1]
        seconds = float(os.environ.get("SWEEPERSIM_FUZZ_SECONDS", 0))
        rng, begun, count = random.Random(0x5EED), time.monotonic(), 0
        tracemalloc.start()
        self.addCleanup(tracemalloc.stop)
        while time.monotonic() - begun < seconds if seconds else count < 1500:
            count += 1
            data = bytearray(rng.choice(good))
            for _ in range(rng.choice((1, 1, 2, 4))):
                at, piece = rng.randrange(len(data) + 1), rng.choice((1, 2, 8, 16, 64))
                kind = rng.randrange(5)
                if kind == 0:
                    del data[at:]
                elif kind == 1 and at < len(data):
                    data[at] ^= 1 << rng.randrange(8)
                elif kind == 2:
                    size = rng.choice((2, 4, 8))
                    data[at:at + size] = (rng.choice(numbers) % 2**(8 * size)).to_bytes(size, "little")
                elif kind == 3:
                    del data[at:at + piece]
                else:
                    data[at:at] = data[at:at + piece] * rng.choice((1, 2, 100))
            tracemalloc.reset_peak()
            try:
                reader = t.Capture(io.BytesIO(data))
                t.summary(reader)
                for name in reader.streams.values():
                    t.export(reader, io.StringIO(), name, None, 0, None, None)
                    t.export(reader, io.StringIO(), name, None, 0, 4 * t.HZ, 8)
            except ValueError:
                pass
            except Exception as fault:
                self.fail(f"{fault!r} on {bytes(data)!r}")
            self.assertLess(tracemalloc.get_traced_memory()[1], 64 << 20, bytes(data))


if __name__ == "__main__":
    unittest.main()
