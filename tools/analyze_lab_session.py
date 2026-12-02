"""Write ANALYSIS.md and trajectory PNGs for an EV3 lab session.

Matplotlib is required for PNGs. In SUMMARY.md, record tape observations as
"Baseline physical residual: 27 deg CW" and
"Compensated physical residual: 2 deg CCW". For repeated probes, prefix each
observation with its log filename and a colon. Observations can also be added
to the end of the corresponding log or the turn-bias row's CSV observed field.
Use e.g. "S3 black rgb_mean=(1,2,3)" for a separately measured black RGB spot.
"""

import argparse
import ast
import csv
from collections import defaultdict
from contextlib import redirect_stdout
from itertools import combinations
from math import ceil, dist, isfinite
from pathlib import Path
import re
from statistics import mean
from urllib.parse import quote

if __package__:
    from . import parse_logs
    from .run_log import DEFAULT_PLOW_WIDTH_MM, coverage_percent, decode_log, parse_run
    from .summarize_runs import find_logs, print_markdown
else:
    import parse_logs
    from run_log import DEFAULT_PLOW_WIDTH_MM, coverage_percent, decode_log, parse_run
    from summarize_runs import find_logs, print_markdown

ROOT = Path(__file__).resolve().parents[1]
NUMBER = r"[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?"
TURN_RESULT = re.compile(
    rf"^(Baseline|Compensated,\s*(?:cw|ccw)) encoder_heading_deg ({NUMBER}) "
    rf"compensated_odom_heading_deg ({NUMBER})\s*$", re.M | re.I
)
FLOOR_RESULT = re.compile(
    rf"\b(baseline|uncompensated|compensated)(?:\s*,\s*(?:cw|ccw))?\s+"
    rf"(?:physical\s+)?residual(?:\s+degrees)?\s*[:=]?\s*({NUMBER})"
    r"\s*(?:deg(?:ree)?s?|°)?\s*(ccw|cw)\b", re.I
)
RELEASE = re.compile(
    r"^RELEASE ([cd]) .*?\bstart_ms (\d+) length_ms (\d+) open_at_stop (True|False)\s*$", re.M
)
TOUCH_END = re.compile(
    r"^([cd]) .*?\bcompleted (True|False) .*? released (True|False) "
    r"longest_observed_release_ms (\d+)\s*$", re.M
)
SURFACES = ("red", "white", "black", "floor")
RGB_MEAN = re.compile(
    rf"^\s*(?:(S3|S4)\s+)?(red|finish|white|black|floor)\s+"
    rf"rgb_mean=\(\s*({NUMBER}),\s*({NUMBER}),\s*({NUMBER})\s*\)"
    rf"(?:\s+bright ({NUMBER})\.\.({NUMBER}))?", re.M | re.I
)
RGB_BLOCK = re.compile(r"^(S[34]) floor (\[.*?\]) white (\[.*\])\s*$", re.M)
MISSION_EVENT = re.compile(
    r"^(?:POSE|ARENA|LANE|CAPTURE|LOSS|RECOVER|DELIVERED|EXIT|FRAME)(?:\s|$)", re.M
)


def limits():
    """Read the literal constants without importing the robot configuration."""
    files = (("config.py", {"LOST_MS", "MISSION_MAX_MS"}), ("probe_turn_bias.py", {"PAIRS"}))
    result = {}
    for name, keys in files:
        tree = ast.parse((ROOT / "src" / name).read_text(encoding="utf-8"))
        for node in tree.body:
            if isinstance(node, ast.Assign):
                for target in node.targets:
                    if isinstance(target, ast.Name) and target.id in keys:
                        result[target.id] = ast.literal_eval(node.value)
    return result


def read_text(path):
    return decode_log(path.read_bytes())


def floor_results(text, name, only_named=False):
    result = {}
    for line in text.splitlines():
        has_filename = re.search(r"\.(?:log|txt)\b", line, re.I)
        if (has_filename or only_named) and name.casefold() not in line.casefold():
            continue
        for phase, value, direction in FLOOR_RESULT.findall(line):
            value = abs(float(value))
            if isfinite(value):
                result[phase.lower() == "compensated"] = value if direction.lower() == "cw" else -value
    return result


def heading(value):
    if value is None:
        return "—"
    if value == 0:
        return "0.00°"
    return f"{value:+.2f}° ({'CW' if value > 0 else 'CCW'})"


def turn_rows(path, text, notes, count, turns, warn, decide):
    results = TURN_RESULT.findall(text)
    if len(results) != 2 or results[0][0].lower() != "baseline" or not results[1][0].lower().startswith("compensated"):
        warn(path, "turn probe skipped because a complete baseline/compensated pair is missing")
        return []
    readings = floor_results(notes, path.name, only_named=count > 1)
    readings.update(floor_results(text, path.name))
    baseline, compensated = readings.get(False), readings.get(True)
    bias = None if baseline is None else baseline / turns
    shrank = None if None in (baseline, compensated) else abs(compensated) < abs(baseline)
    if shrank is None:
        decide(path, "Physical tape residuals are missing for one or both passes.")
    elif not shrank:
        decide(path, "Compensation did not reduce the magnitude of the physical residual.")
    rows = [
        (path.name, label, heading(float(encoder)), heading(float(odom)),
         heading(readings.get(index == 1)),
         heading(readings[index == 1] / turns) if (index == 1) in readings else None,
         ("yes" if shrank else "no") if index == 1 and shrank is not None else None)
        for index, (label, encoder, odom) in enumerate(results)
    ]
    if bias is not None:
        direction = f'"{"cw" if bias > 0 else "ccw"}"' if bias else "undetermined"
        suggestion = f"`TURN_BIAS_DEG = {abs(bias):.4f}`, `TURN_BIAS_DIR = {direction}`"
    else:
        suggestion = "TURN_BIAS_DEG / TURN_BIAS_DIR unavailable pending the baseline tape measurement"
    print(f"- {path.name} (suggestion, verify against floor observation) {suggestion}")
    return rows


def touch_rows(path, text, lost_ms, warn, decide):
    releases = defaultdict(list)
    for section, _, length, open_at_stop in RELEASE.findall(text):
        releases[section].append((int(length), open_at_stop == "True"))
    ends = {section: (complete, released, longest)
            for section, complete, released, longest in TOUCH_END.findall(text)}
    rows = []
    for section, label in (("c", "c · straight push"), ("d", "d · +90° turn")):
        durations = sorted(length for length, _ in releases[section])
        longest = max(durations, default=0)
        end = ends.get(section)
        if end is None or end[1] != str(bool(durations)) or int(end[2]) != longest:
            warn(path, f"touch {section} skipped because readings or completion record are missing")
            continue
        over = sum(length > lost_ms for length in durations)
        open_count = sum(open_at_stop for _, open_at_stop in releases[section])
        if end[0] == "False":
            decide(path, f"Touch {section} motion did not complete.")
        if over:
            decide(path, f"Touch {section} had {over} release(s) longer than LOST_MS ({lost_ms} ms).")
        if open_count:
            decide(path, f"Touch {section} had {open_count} release(s) still open at stop.")
        p95 = durations[ceil(len(durations) * 0.95) - 1] if durations else None
        rows.append((path.name, label, len(durations), longest if durations else None, p95,
                     over, open_count, f"Motion completed {end[0].lower()}"))
    approach = re.search(r"^e touch_fired (True|False) distance_mm (\S+) time_ms (\d+)\s*$", text, re.M)
    if approach:
        fired, distance, time = approach.groups()
        rows.append((path.name, "e · angled approach", None, None, None, None, None,
                     f"Touch fired {fired.lower()} at {distance} mm / {time} ms"))
        if fired == "False":
            decide(path, "Touch e did not fire on angled approach.")
    else:
        warn(path, "touch e skipped because the angled approach result is missing")
    return rows


def valid_rgb(rgb):
    return (isinstance(rgb, (list, tuple)) and len(rgb) == 3
            and all(type(value) in (int, float) and 0 <= value <= 100 for value in rgb))


def calibration_rows(source, text, parsed, spots, warn, decide):
    marker = re.search(r"^MARKER CAL (left|right)\b", text, re.M)
    spot = {"left": "S3", "right": "S4"}.get(marker[1]) if marker else None
    marker_result = [row["result"] for row in parsed if row["kind"] == "calibrate_marker"]
    status = dict(re.findall(r"^(S[34]) RESULT (PASS|FAIL)\s*$", text, re.M))
    if marker and not any(result.startswith("RESULT:") for result in marker_result):
        warn(source, "marker calibration skipped because its RESULT is missing")
        return
    for result in marker_result:
        if result.startswith(("RESULT: FAIL", "PROBLEM:")):
            decide(source, result)
    for sensor, result in status.items():
        if result == "FAIL":
            decide(source, f"{sensor} RGB calibration reported FAIL.")
    blocks = RGB_BLOCK.findall(text)
    for sensor in status.keys() - {sensor for sensor, _, _ in blocks}:
        warn(source, f"{sensor} RGB calibration skipped because its sample block is missing or incomplete")
    for sensor, floor, white in blocks:
        for surface, raw in (("floor", floor), ("white", white)):
            try:
                samples = ast.literal_eval(raw)
            except (SyntaxError, ValueError):
                samples = ()
            if not samples or not all(valid_rgb(rgb) for rgb in samples):
                warn(source, f"{sensor} {surface} RGB samples skipped because the list is incomplete or invalid")
                continue
            values = [mean(rgb) for rgb in samples]
            spots[sensor][surface].append(
                (source, tuple(map(mean, zip(*samples))), (min(values), max(values)))
            )
    for sensor, surface, red, green, blue, low, high in RGB_MEAN.findall(text):
        sensor = sensor.upper() or spot
        rgb = tuple(map(float, (red, green, blue)))
        if not sensor or not valid_rgb(rgb):
            warn(source, f"{surface} RGB reading skipped because the spot or RGB values are invalid")
            continue
        bright = (float(low), float(high)) if low and high else None
        if bright is not None and not 0 <= bright[0] <= bright[1] <= 100:
            warn(source, f"{sensor} {surface} brightness range skipped because it is invalid")
            bright = None
        surface = "red" if surface.lower() == "finish" else surface.lower()
        spots[sensor][surface].append((source, rgb, bright))


def show_calibration(spots, decide):
    rows, margins = [], []
    for sensor in ("S3", "S4"):
        values = spots[sensor]
        for surface in SURFACES:
            if not values[surface]:
                decide(sensor, f"No RGB measurement for {surface}.")
            for source, rgb, _ in values[surface]:
                rows.append((sensor, surface, "(" + ", ".join(f"{v:.2f}" for v in rgb) + ")", source))
        for a, b in combinations(SURFACES, 2):
            first, second = values[a], values[b]
            if not first or not second:
                margins.append((sensor, f"{a} / {b}", None, None))
                continue
            rgb_margin = min(dist(rgb_a, rgb_b) for _, rgb_a, _ in first for _, rgb_b, _ in second)
            # Positive means all measured brightness ranges are separated.
            first_ranges = [bright for _, _, bright in first if bright is not None]
            second_ranges = [bright for _, _, bright in second if bright is not None]
            gaps = [max(low_a - high_b, low_b - high_a)
                    for low_a, high_a in first_ranges for low_b, high_b in second_ranges]
            margins.append((sensor, f"{a} / {b}", rgb_margin, min(gaps) if gaps else None))
            if rgb_margin == 0:
                decide(sensor, f"{a} and {b} have identical measured RGB means.")
        for source_a, _, white in values["white"]:
            for source_b, _, floor in values["floor"]:
                if source_a == source_b and white and floor and white[0] - floor[1] < 3:
                    decide(sensor, f"{source_a} white/floor brightness gap is below 3.")
    print_markdown(("Spot", "Surface", "Mean RGB", "Source"), rows)
    print("\nRGB distance is the smallest Euclidean distance between recorded means. "
          "Brightness gap is the smallest separation between recorded ranges. "
          "Negative values indicate overlap.\n")
    print_markdown(("Spot", "Surfaces", "RGB distance", "Brightness gap"), margins)


def mission_row(path, text, parsed, folder, maximum, warn, decide):
    summary = next((row for row in parsed if row["kind"] == "mission"), {})
    startup = re.search(r"^=== mission ===\s*\n(\w+)", text, re.M)
    tags = set(re.split(r"[^a-z0-9]+", path.stem.lower()))
    mode = summary.get("mode") or (startup[1] if startup else None)
    if not mode:
        modes = tags & {"full", "sweep", "capture"}
        mode = next(iter(modes)) if len(modes) == 1 else "unknown"
    if mode not in ("sweep", "full", "unknown"):
        return None
    run = parse_run(text)
    if run.exit_reason is None:
        reason = summary.get("result", "")
        if reason.startswith("ARM REFUSED"):
            decide(path, reason)
        warn(path, "mission skipped because a complete EXIT line is missing")
        return None
    duration = run.exit_ms
    counts = {kind: len(run.events[kind]) for kind in ("DELIVERED", "LOSS", "RECOVER")}
    turn = blocked = rejected = 0
    telemetry = text.partition("==== SUMMARY ====")[0]
    for line in telemetry.splitlines():
        event = re.sub(r"^\[\s*\d+\]\s*", "", line).strip()
        if event.startswith("EXIT "):
            continue
        turn += event.startswith("turn FAILED")
        blocked += "release blocked" in event.lower() or event.startswith("deliver: release_blocked")
        rejected += bool(re.match(r"line squar(?:e|ing)\b", event) and "rejected" in event)
    blocked = max(blocked, int("release blocked" in run.exit_reason.lower()))
    coverage, source = None, None
    records = re.findall(r"^COVERAGE (\d+) (\d+) (\d+)\s*$", text, re.M)
    if records:
        cell, covered, total = map(int, records[-1])
        if cell > 0 and 0 <= covered <= total and total > 0:
            coverage, source = covered / total, "on-board"
    if coverage is None:
        if re.search(r"^COVERAGE\b", text, re.M):
            warn(path, "invalid on-board COVERAGE record")
        estimate = coverage_percent(run, DEFAULT_PLOW_WIDTH_MM)
        if estimate is not None:
            coverage, source = estimate / 100, "path estimate"
    if coverage is None:
        decide(path, "Coverage unavailable.")
    for count, label in ((turn, "failed turn(s)"), (blocked, "blocked release(s)"),
                         (rejected, "rejected line square(s)"), (counts["LOSS"], "tyre loss(es)")):
        if count:
            decide(path, f"{count} {label}.")
    if not duration or duration > maximum:
        decide(path, f"Duration {duration} ms is outside 1–{maximum} ms.")
    if run.exit_reason.startswith(("ABORT", "FAIL", "DELIVERY_UNCONFIRMED")) or (
        mode == "full" and not run.exit_reason.startswith("DELIVERED")
    ):
        decide(path, f"EXIT {run.exit_reason}")
    if mode == "sweep" and run.events["CAPTURE"]:
        decide(path, "CAPTURE during an empty-arena sweep.")
    for dropped in re.findall(r"^LOGDROP ([1-9]\d*)\s*$", text, re.M):
        decide(path, f"LOGDROP {dropped}. Event counts may be incomplete.")
    link = None
    try:
        if __package__:
            from .plot_run import plot_run
        else:
            from plot_run import plot_run
        output = folder / f"{path.name}.png"
        plot_run(run, output)
        link = f"[PNG]({quote(output.name)})"
    except (ImportError, OSError, ValueError, ArithmeticError) as error:
        warn(path, f"could not render trajectory ({error})")
    fraction = None if coverage is None else f"{coverage:.4f} ({coverage:.1%}, {source})"
    return (path.name, mode, run.exit_reason, counts["DELIVERED"], counts["LOSS"], counts["RECOVER"],
            duration, turn, blocked, rejected, run.first_time("CAPTURE"), fraction, link)


def analyze(folder):
    warnings, decisions = [], []

    def warn(source, message):
        warnings.append(f"{getattr(source, 'name', source)} · {message}")

    def decide(source, message):
        decisions.append(f"{getattr(source, 'name', source)} · {message}")

    paths = find_logs(folder / "logs") if (folder / "logs").is_dir() else []
    logs = {}
    for path in paths:
        try:
            logs[path] = read_text(path)
        except OSError as error:
            warn(path, str(error))
    if not logs:
        warn("logs", "no readable log files found")
    notes = ""
    for name in ("SUMMARY.md", "run-sheet-v3.csv"):
        try:
            text = read_text(folder / name)
            if name.endswith(".md"):
                notes += "\n" + text
                continue
            for row in csv.DictReader(text.splitlines(keepends=True)):
                notes += "\n" + (row.get("observed") or "")
                result = (row.get("result") or "").strip()
                if re.match(r"^(?:FAIL|ABORT|STOP|OPEN|INCONSISTENT)\b", result, re.I):
                    decide(row.get("run") or name, result)
        except (OSError, csv.Error) as error:
            warn(name, f"could not read session notes ({error})")

    configured = limits()
    turns = 2 * configured["PAIRS"]
    lost_ms = configured["LOST_MS"]
    turn_logs = [path for path, text in logs.items() if re.search(
        r"turn[-_ ]bias|^Baseline (?:bias correction|encoder_heading_deg)", path.name + "\n" + text, re.M | re.I
    )]
    print("# EV3 lab session analysis\n")
    print(f"## Turn bias\n\nCW is positive. Per-turn physical residuals divide the tape reading by {turns}.\n")
    turn = [row for path in turn_logs
            for row in turn_rows(path, logs[path], notes, len(turn_logs), turns, warn, decide)]
    if turn:
        print()
        print_markdown(("Log", "Pass", "Encoder heading", "Compensated odometry", "Physical residual",
                        "Residual per turn", "Residual shrank"), turn)
    else:
        print("No complete turn probes found.")

    print(f"\n## Touch\n\nLOST_MS is {lost_ms} ms from this checkout. P95 uses nearest rank. "
          "Still-open releases contribute their observed lower bound.\n")
    touch, runs = [], []
    spots = defaultdict(lambda: defaultdict(list))
    for path, text in logs.items():
        if path in turn_logs:
            continue
        parsed = parse_logs.parse_text(text, path.name)
        if re.search(r"^(?:RELEASE [cd]|[cd] .*(?:completed|SKIPPED)|e (?:touch_fired|SKIPPED))", text, re.M
                     ) or re.search(r"touch[-_ ]motion|probe[-_ ]touch[-_ ]?[cde]\b", path.stem, re.I):
            touch.extend(touch_rows(path, text, lost_ms, warn, decide))
        elif MISSION_EVENT.search(text) or "=== mission ===" in text or any(row["kind"] == "mission" for row in parsed) or re.search(
            r"(?:^|[^a-z])(sweep|full)(?:[^a-z]|$)", path.stem, re.I
        ):
            row = mission_row(path, text, parsed, folder, configured["MISSION_MAX_MS"], warn, decide)
            if row:
                runs.append(row)
        elif re.search(r"^MARKER CAL|^S[34] (?:floor|RESULT)|rgb_mean=", text, re.M):
            calibration_rows(path.name, text, parsed, spots, warn, decide)
        elif re.search(r"rgb[-_ ]edge|marker[-_ ](?:left|right)", path.stem, re.I):
            warn(path, "RGB calibration skipped because no complete readings were found")
        elif not text.strip() or re.search(r"Traceback \(most recent call last\)", text):
            warn(path, "empty or interrupted log skipped")
    calibration_rows("SUMMARY.md / run-sheet-v3.csv", notes, [], spots, warn, decide)
    print_markdown(("Log", "Section", "Releases", "Max ms", "P95 ms", "Count > LOST_MS",
                    "Open at stop", "Result"), touch)
    print("\n## Calibration\n")
    show_calibration(spots, decide)
    print("\n## Sweep and full runs\n\nOutcome comes from EXIT. DELIVERED is the robot's reported event. "
          "The trajectory shows the plotter's swept-path estimate.\n")
    print_markdown(("Log", "Mode", "EXIT outcome", "DELIVERED", "LOSS", "RECOVER", "Duration ms",
                    "turn FAILED", "release blocked", "Rejected line squaring", "First CAPTURE ms",
                    "Coverage fraction", "Trajectory"), runs)
    print("\n## Decisions\n")
    for decision in dict.fromkeys(decisions or ["No recorded measurements triggered the checks."]):
        print(f"- {decision}")
    if warnings:
        print("\n## Warnings\n")
        for warning in dict.fromkeys(warnings):
            print(f"- {warning}")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("folder", type=Path, help="session folder containing logs/, run-sheet-v3.csv and SUMMARY.md")
    args = parser.parse_args()
    if not args.folder.is_dir():
        parser.error(f"session folder does not exist: {args.folder}")
    report = args.folder / "ANALYSIS.md"
    try:
        with report.open("w", encoding="utf-8") as output, redirect_stdout(output):
            analyze(args.folder)
    except OSError as error:
        parser.error(str(error))
    print(f"Wrote {report}")


if __name__ == "__main__":
    main()
