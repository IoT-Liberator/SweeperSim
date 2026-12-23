# SPDX-License-Identifier: Apache-2.0
"""Invented per-delivery truth and a pose trace with deliberate publication delay."""
import math
from pathlib import Path
import tempfile
import unittest

from slam_matcher_eval import HZ, PoseSeries, PublishedPoses, alignment, playback, read_record


class PlaybackTimingTest(unittest.TestCase):
    def test_errors_use_pose_reference_with_one_fixed_alignment(self):
        with tempfile.TemporaryDirectory() as work:
            record = Path(work) / "invented.rec"
            trace = Path(work) / "poses.csv"
            # Truth moves at 1 m/s and 1 rad/s. The pose at 0.96 s was
            # published at 0.98 s and is still the newest at 1.00 s.
            record.write_text(
                f"# slam-record v1\nT 0 10 5 0\n"
                f"T {HZ // 2} 10.5 5 0.5\nT {HZ} 11 5 1\n"
                f"T {2 * HZ} 12 5 2\n"
            )
            trace.write_text(
                "delivery_tick,pose_tick,x,y,yaw,state,valid\n"
                f"{98 * HZ // 100},{96 * HZ // 100},0.96,0,0.96,tracking,1\n"
            )
            truth = PoseSeries(read_record(record)[2])
            frame = alignment(truth.value[0], (0, 0, 0))
            result = playback([], PublishedPoses(trace), truth, frame, 0, legacy=True)
            self.assertEqual(result["reference_tick"]["n"], 1)
            self.assertLess(max(result["reference_tick"]["max"]), 1e-12)
            legacy = result["legacy_delivery_tick"]["max"]
            self.assertAlmostEqual(legacy[0], 0.04)
            self.assertAlmostEqual(legacy[1], math.degrees(0.04))
            self.assertEqual(result["unscored"], 1)


if __name__ == "__main__":
    unittest.main()
