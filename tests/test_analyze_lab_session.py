"""End-to-end checks for the lab session report and trajectory files."""

import importlib.util
from pathlib import Path
import shutil
import tempfile
import unittest

from test_run_plot_tools import TOOLS, run_tool


class TestAnalyzeLabSession(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.folder = Path(directory.name) / "lab session"
        self.logs = self.folder / "logs"
        self.logs.mkdir(parents=True)
        self.write("SUMMARY.md", "# Floor observations\n")
        self.write("run-sheet-v3.csv", "run,observed,result\n")

    def write(self, name, contents, encoding="utf-8"):
        (self.folder / name).write_text(contents, encoding=encoding)

    def report(self):
        run_tool("analyze_lab_session.py", self.folder)
        return (self.folder / "ANALYSIS.md").read_text(encoding="utf-8")

    def test_probes_and_spot_margins(self):
        self.write("SUMMARY.md", "# Floor observations\n- Baseline physical residual: 27 deg CCW\n")
        self.write("run-sheet-v3.csv",
                   "run,observed,result\nturn-bias,Compensated physical residual: 2 deg CW,\n"
                   "rgb,,FAIL poor contrast\n")
        self.write("logs/probe_turn_bias.log",
                   "Baseline bias correction deg/turn: 0.0\n"
                   "Baseline encoder_heading_deg 0.5 compensated_odom_heading_deg 0.5\n"
                   "Compensated, ccw bias correction deg/turn: -1.35\n"
                   "Compensated, ccw encoder_heading_deg 27.5 compensated_odom_heading_deg 0.5\n",
                   encoding="utf-16")
        self.write("logs/probe_touch_cde.log",
                   "RELEASE c 1000 mm push start_ms 25 length_ms 40 open_at_stop False\n"
                   "RELEASE c 1000 mm push start_ms 100 length_ms 400 open_at_stop False\n"
                   "RELEASE c 1000 mm push start_ms 800 length_ms 450 open_at_stop True\n"
                   "c 1000 mm push completed False distance_mm 690.0 angle_deg 0.0 released True "
                   "longest_observed_release_ms 450\n"
                   "d +90 turn completed True distance_mm 0.0 angle_deg 90.0 released False "
                   "longest_observed_release_ms 0\n"
                   "e touch_fired False distance_mm 250.0 time_ms 720\n")
        self.write("logs/rgb-edge.log",
                   "S3 RESULT PASS\nS3 floor [(2, 2, 2), (4, 4, 4)] white [(20, 20, 20)]\n"
                   "S4 RESULT FAIL\nS4 floor [(8, 8, 8)] white [(10, 10, 10)]\nRGB FAIL\n")
        self.write("logs/marker-left.log",
                   "MARKER CAL left\nfinish  rgb_mean=(20.0,2.0,2.0) bright 8.0..8.0\n"
                   "floor   rgb_mean=(3.0,3.0,3.0) bright 2.0..4.0\n"
                   "white   rgb_mean=(20.0,20.0,20.0) bright 20.0..20.0\n"
                   "==== RESULT: PASS ====\n")
        self.write("logs/marker-right.log",
                   "MARKER CAL right\nfinish  rgb_mean=(18.0,3.0,3.0) bright 8.0..8.0\n"
                   "==== RESULT: FAIL ====\nPROBLEM: overlap: finish ~ floor\n")
        with (self.folder / "SUMMARY.md").open("a", encoding="utf-8") as notes:
            notes.write("S3 black rgb_mean=(1,1,1)\nS4 black rgb_mean=(2,2,2)\n")

        report = self.report()
        self.assertIn('suggestion, verify against floor observation', report)
        self.assertIn('`TURN_BIAS_DEG = 1.3500`, `TURN_BIAS_DIR = "ccw"`', report)
        self.assertIn("| +0.50° (CW) | -27.00° (CCW) | -1.35° (CCW) |", report)
        self.assertIn("| +2.00° (CW) | +0.10° (CW) | yes |", report)
        self.assertIn("| c · straight push | 3 | 450 | 450 | 1 | 1 |", report)
        self.assertIn("| d · +90° turn | 0 | — | — | 0 | 0 |", report)
        self.assertIn("Touch e did not fire", report)
        self.assertIn("| S3 | floor | (3.00, 3.00, 3.00) | rgb-edge.log |", report)
        self.assertIn("| S4 | red | (18.00, 3.00, 3.00) | marker-right.log |", report)
        self.assertIn("| S3 | white / floor | 29.44 | 16.00 |", report)
        self.assertIn("white/floor brightness gap is below 3", report)
        self.assertIn("overlap: finish ~ floor", report)
        self.assertIn("FAIL poor contrast", report)
        self.assertNotIn("## Warnings", report)

    def test_partial_logs_and_missing_floor_measurements(self):
        self.write("logs/full-cut.log",
                   "ARENA 0 0 1100 730\nPOSE 0 100 120 0\nCAPTURE 350 140 120\n"
                   "==== SUMMARY ====\nmode \nEXIT 450")
        self.write("logs/sweep-cut.log", "ARENA 0 0 1100 730\nPOSE\nCAPTURE")
        self.write("logs/probe_turn_bias.log",
                   "Baseline encoder_heading_deg 0.5 compensated_odom_heading_deg 0.5\n"
                   "Compensated, cw encoder_heading_deg -27.0 compensated_odom_heading_deg 0.0\n")
        self.write("logs/turn-bias-short.log",
                   "Baseline encoder_heading_deg 0.5 compensated_odom_heading_deg 0.5\n"
                   "Compensated, cw ABORTED: turn stall or timeout\n")
        self.write("logs/probe_touch_cde.log",
                   "RELEASE c 1000 mm push start_ms 25 length_ms 45 open_at_stop False\n")
        self.write("logs/marker-short.log", "MARKER CAL right\nfloor rgb_mean=(2,2,2)\n")

        report = self.report()
        self.assertNotIn("| full-cut.log |", report)
        self.assertNotIn("| sweep-cut.log |", report)
        self.assertIn("full-cut.log · mission skipped", report)
        self.assertIn("sweep-cut.log · mission skipped", report)
        self.assertIn("turn-bias-short.log · turn probe skipped", report)
        self.assertIn("touch c skipped", report)
        self.assertIn("marker-short.log · marker calibration skipped", report)
        self.assertIn("unavailable pending the baseline tape measurement", report)
        self.assertFalse(list(self.folder.glob("*.png")))

    @unittest.skipUnless(importlib.util.find_spec("matplotlib"), "trajectory tests require matplotlib")
    def test_run_outcomes_and_trajectory_images(self):
        shutil.copyfile(TOOLS / "samples" / "example_centre.txt", self.logs / "sample centre.log")
        self.write("logs/02-full.log",
                   "=== mission ===\nfull\nARENA 0 0 1100 730\nPOSE 0 100 120 0\n"
                   "POSE 250 160 120 0\nCAPTURE 240 140 120\nLOSS 420 170 120\n"
                   "RECOVER 600 180 120\nCAPTURE 610 180 120\n"
                   "[   300] turn FAILED: 20 of 90 raw deg (stall)\n"
                   "[   620] line square: rejected +10.0 deg\n"
                   "[   680] line square: spot 1 inconsistent with wall k0 s1, rejected\n"
                   "[   800] deliver: release_blocked\n"
                   "COVERAGE 50 80 100\nEXIT 900 DELIVERY_UNCONFIRMED (release blocked)\n"
                   "==== SUMMARY ====\nmode full sense rgb\n"
                   "result: DELIVERY_UNCONFIRMED (release blocked)\ntime_ms 910\n")
        self.write("logs/03-sweep.log",
                   "ARENA 0 0 1100 730\nPOSE 0 100 120 0\nPOSE 250 160 120 0\n"
                   "COVERAGE 50 4 0\nEXIT 300 END sweep\n")

        report = self.report()
        self.assertIn("| sample centre.log | unknown | success | 1 | 1 | 1 | 30500 |", report)
        self.assertIn("[PNG](sample%20centre.log.png)", report)
        self.assertIn("| 02-full.log | full | DELIVERY_UNCONFIRMED (release blocked) | "
                      "0 | 1 | 1 | 900 | 1 | 1 | 2 | 240 | 0.8000 (80.0%, on-board) |",
                      report)
        self.assertIn("| 03-sweep.log | sweep | END sweep | 0 | 0 | 0 | 300 |", report)
        self.assertIn("path estimate", report)
        self.assertIn("invalid on-board COVERAGE record", report)
        self.assertIn("1 blocked release(s)", report)
        for name in ("sample centre", "02-full", "03-sweep"):
            self.assertEqual((self.folder / f"{name}.log.png").read_bytes()[:8], b"\x89PNG\r\n\x1a\n")


if __name__ == "__main__":
    unittest.main()
