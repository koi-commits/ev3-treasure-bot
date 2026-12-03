"""Desktop log parser, plot and run summary tests."""

import codecs
import csv
import importlib.util
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

TOOLS = Path(__file__).resolve().parents[1] / "tools"
sys.path.insert(0, str(TOOLS))

from run_log import coverage_percent, parse_run, read_run  # noqa: E402


def run_tool(script, *args):
    return subprocess.run(
        [sys.executable, str(TOOLS / script), *map(str, args)],
        check=True, capture_output=True, text=True, encoding="utf-8",
        env={**os.environ, "PYTHONIOENCODING": "utf-8"},
    )


class TestRunLog(unittest.TestCase):
    def test_encoding_and_partial_lines(self):
        log = (
            "Robot ready — 電源\r\nARENA 0 0 1000 400\r\nLANE 2 0 200 1000 200\r\n"
            "POSE 100 100 200 10\r\nPOSE 0 0 200 0\r\n"
            "debug CAPTURE 15 1 2\r\nCAPTURE 110 100 200\r\n"
            "CAPTURE 120 102 200\r\nLOSS 130 NaN 0\r\nRED 140 2 3\r\nMARKER 4 5\r\n"
            "EXIT 150 lost tire | retry\r\nPOSE 160 2"
        )
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "test.log"
            for encoding, bom in (
                ("utf-8", b""), ("utf-8", codecs.BOM_UTF8),
                ("utf-16-le", b""), ("utf-16-le", codecs.BOM_UTF16_LE),
            ):
                with self.subTest(encoding=encoding, bom=bom):
                    path.write_bytes(bom + log.encode(encoding))
                    run = read_run(path)
                    self.assertEqual(run.arena, (0, 0, 1000, 400))
                    self.assertEqual(run.lanes, [(0, 200, 1000, 200)])
                    self.assertEqual(run.poses, [(0, 0, 200), (100, 100, 200)])
                    self.assertEqual(run.first_time("CAPTURE"), 110)
                    self.assertEqual(run.events["LOSS"], [])
                    self.assertEqual(run.events["RED"], [(140, 2, 3)])
                    self.assertEqual(run.marker, (4, 5))
                    self.assertEqual(run.outcome, "lost tire | retry")
                    self.assertEqual(run.end_ms, 150)

    def test_coverage_clips_path_and_counts_overlap_once(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "test.log"
            path.write_text(
                "ARENA 0 0 1000 400\nPOSE 0 -100 200 0\n"
                "POSE 100 1100 200 0\nPOSE 200 -100 200 180\n",
                encoding="utf-8",
            )
            run = read_run(path)
            self.assertEqual(coverage_percent(run, 120), 30)
            self.assertEqual(coverage_percent(run, 60), 15)
            run.poses = [(0, 500, 200)]
            self.assertAlmostEqual(coverage_percent(run, 120), math.pi * 60**2 / 4000, delta=0.05)
            run.poses = [(0, 500, -100)]
            self.assertEqual(coverage_percent(run, 120), 0)
            run.poses = []
            self.assertIsNone(coverage_percent(run, 120))

    def test_diagonal_coverage_matches_capsule_area(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "test.log"
            path.write_text(
                "ARENA 0 0 1000 1000\nPOSE 0 800 200 135\nPOSE 100 200 800 135\n",
                encoding="utf-8",
            )
            expected = (120 * math.hypot(600, 600) + math.pi * 60**2) / 10000
            self.assertAlmostEqual(coverage_percent(read_run(path), 120), expected, delta=0.2)


@unittest.skipUnless(importlib.util.find_spec("matplotlib"), "plot tests require matplotlib")
class TestPlotRun(unittest.TestCase):
    def test_buffered_poses_before_first_success_use_a_separate_grey_path(self):
        from matplotlib.collections import LineCollection
        from matplotlib.figure import Figure
        from plot_run import BEFORE_LOCALISATION, plot_run

        run = parse_run(
            "[  100] arena axis 0 W1 at 0\nARENA 0 0 500 500\n"
            "POSE 200 -100 95 0\nPOSE 0 -300 95 0\n"
            "[  300] localized: bounds [[0, 500], [0, 500]] dims [500, 500]\n"
            "POSE 300 100 95 0\n"
            "[  350] line square: re-anchored in a fresh frame\n"
            "POSE 400 200 95 0\nARENA 0 0 550 500\nEXIT 450 done\n"
        )
        with patch.object(Figure, "savefig", autospec=True) as save:
            plot_run(run, "unused.png")
        aligned, before, _time_scale = save.call_args.args[0].axes
        grey, = before.lines
        self.assertEqual(grey.get_label(), BEFORE_LOCALISATION)
        self.assertEqual(grey.get_linestyle(), "--")
        self.assertEqual(grey.get_color(), "#aeb5bf")
        self.assertEqual(list(grey.get_xdata()), [-300, -100])
        self.assertEqual(len(before.patches), 0)
        self.assertEqual(len(before.images), 0)
        self.assertGreater(aligned.get_xlim()[0], -100)
        path, = [item for item in aligned.collections if isinstance(item, LineCollection)]
        self.assertEqual(path.get_segments()[0].tolist(), [[100, 95], [200, 95]])
        self.assertEqual(len(path.get_segments()), 1)

    def test_failed_survey_does_not_draw_a_provisional_arena(self):
        from matplotlib.figure import Figure
        from plot_run import BEFORE_LOCALISATION, plot_run

        for marker in ("[   50] arena axis 0 W1 at 0", "FRAME odometry"):
            with self.subTest(marker=marker):
                run = parse_run(
                    f"ARENA 0 0 500 500\n{marker}\nPOSE 0 -100 95 0\n"
                    "POSE 100 -90 95 0\nEXIT 150 FAIL localize\n"
                )
                with patch.object(Figure, "savefig", autospec=True) as save:
                    plot_run(run, "unused.png")
                axis, = save.call_args.args[0].axes
                self.assertEqual(axis.lines[0].get_label(), BEFORE_LOCALISATION)
                self.assertEqual(len(axis.patches), 0)
                self.assertEqual(len(axis.images), 0)

    def test_sample_and_partial_logs_render(self):
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            sample = TOOLS / "samples" / "example_centre.txt"
            example = folder / "example.png"
            run_tool("plot_run.py", sample, "-o", example)
            partial = folder / "partial.log"
            partial.write_bytes("POSE 200 10 20 90\r\nCAPTURE 200 10".encode("utf-16-le"))
            run_tool("plot_run.py", partial, "--plow-width-mm", 80)
            empty = folder / "empty.log"
            empty.write_text("booting only\n", encoding="utf-8")
            run_tool("plot_run.py", empty)
            for path in (example, partial.with_suffix(".png"), empty.with_suffix(".png")):
                self.assertEqual(path.read_bytes()[:8], b"\x89PNG\r\n\x1a\n")


class TestSummarizeRuns(unittest.TestCase):
    def test_directory_glob_markdown_and_csv(self):
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            (folder / "01_CENTRE.log").write_text(
                "ARENA 0 0 1000 400\nPOSE 0 0 200 0\nPOSE 600 1000 200 0\n"
                "CAPTURE 200 300 200\nLOSS 400 500 200\nRECOVER 450 600 200\n"
                "DELIVERED 600 1000 200\nEXIT 650 success\n",
                encoding="utf-8",
            )
            (folder / "02_centre.txt").write_bytes(
                "CAPTURE 300 2 3\r\nLOSS 400 3 4\r\nEXIT 500 lost | timeout\r\n".encode("utf-16")
            )
            (folder / "03-edge.LOG").write_text("POSE 20 1 2 0\n", encoding="utf-8")
            (folder / "04_corner.log").write_text("EXIT 100 time limit\n", encoding="utf-8")
            (folder / "05_knowledge.txt").write_text("unrelated line\n", encoding="utf-8")
            (folder / "README.txt").write_text("Notes\n", encoding="utf-8")
            output = folder / "scores.csv"
            report = run_tool("summarize_runs.py", folder, "--csv", output, "--plow-width-mm", 60)
            self.assertIn(r"lost \| timeout", report.stdout)
            self.assertIn("### Placement totals", report.stdout)
            with output.open(newline="", encoding="utf-8") as source:
                rows = list(csv.DictReader(source))
            self.assertEqual(len(rows), 5)
            self.assertEqual(
                rows[0],
                {"log": str(folder / "01_CENTRE.log"), "placement": "centre", "outcome": "delivered",
                 "capture_ms": "200", "deliver_ms": "600", "coverage_pct": "15.00", "losses": "1"},
            )
            self.assertEqual(rows[1]["outcome"], "lost | timeout")
            self.assertEqual(rows[1]["coverage_pct"], "")
            self.assertEqual(rows[2]["outcome"], "incomplete")
            self.assertEqual(
                [row["placement"] for row in rows],
                ["centre", "centre", "edge", "corner", "untagged"],
            )
            with (folder / "scores_totals.csv").open(newline="", encoding="utf-8") as source:
                totals = {row["placement"]: row for row in csv.DictReader(source)}
            self.assertEqual(totals["all"]["runs"], "5")
            self.assertEqual(totals["centre"]["losses"], "2")
            self.assertEqual(totals["centre"]["captured"], "2")
            self.assertEqual(totals["centre"]["delivered"], "1")
            self.assertEqual(totals["centre"]["mean_capture_ms"], "250")
            self.assertEqual(totals["centre"]["mean_coverage_pct"], "15.00")
            self.assertIn("delivered (1)", totals["centre"]["outcomes"])

            glob_output = folder / "glob.csv"
            run_tool("summarize_runs.py", folder / "0[12]*", "--csv", glob_output)
            with glob_output.open(newline="", encoding="utf-8") as source:
                self.assertEqual(len(list(csv.DictReader(source))), 2)


if __name__ == "__main__":
    unittest.main()
