"""Print Markdown statistics for a directory or glob of EV3 mission logs."""

import argparse
import csv
import glob
import re
from collections import Counter, defaultdict, namedtuple
from pathlib import Path
from statistics import mean

if __package__:
    from .run_log import DEFAULT_PLOW_WIDTH_MM, coverage_percent, plow_width, read_run
else:
    from run_log import DEFAULT_PLOW_WIDTH_MM, coverage_percent, plow_width, read_run


RunSummary = namedtuple(
    "RunSummary", "log placement outcome capture_ms deliver_ms coverage_pct losses"
)
TOTAL_COLUMNS = (
    "placement", "runs", "captured", "delivered", "mean_capture_ms", "mean_deliver_ms",
    "mean_coverage_pct", "losses", "outcomes",
)


def placement_tag(path):
    tags = set(re.split(r"[^a-z0-9]+", path.stem.lower())) & {"centre", "edge", "corner"}
    return next(iter(tags)) if len(tags) == 1 else "untagged"


def summarize_run(path, width_mm):
    run = read_run(path)
    return RunSummary(
        str(path), placement_tag(path), run.outcome, run.first_time("CAPTURE"),
        run.first_time("DELIVERED"), coverage_percent(run, width_mm), len(run.events["LOSS"]),
    )


def totals_for(placement, rows):
    captures = [row.capture_ms for row in rows if row.capture_ms is not None]
    deliveries = [row.deliver_ms for row in rows if row.deliver_ms is not None]
    coverages = [row.coverage_pct for row in rows if row.coverage_pct is not None]
    outcomes = Counter(row.outcome for row in rows)
    return (
        placement, len(rows), len(captures), len(deliveries),
        mean(captures) if captures else None, mean(deliveries) if deliveries else None,
        mean(coverages) if coverages else None, sum(row.losses for row in rows),
        ", ".join(f"{reason} ({count})" for reason, count in sorted(outcomes.items())),
    )


def grouped_totals(rows):
    groups = defaultdict(list)
    for row in rows:
        groups[row.placement].append(row)
    return [totals_for("all", rows)] + [
        totals_for(tag, group) for tag, group in sorted(groups.items())
    ]


def display_row(row, empty):
    return [
        empty if value is None else f"{value:.2f}" if isinstance(value, float) else str(value)
        for value in row
    ]


def print_markdown(columns, rows):
    print("| " + " | ".join(columns) + " |")
    print("| " + " | ".join("---" for _ in columns) + " |")
    for row in rows:
        values = [value.replace("|", r"\|").replace("\n", " ") for value in display_row(row, "—")]
        print("| " + " | ".join(values) + " |")


def write_csv(path, columns, rows):
    with path.open("w", encoding="utf-8", newline="") as output:
        writer = csv.writer(output)
        writer.writerow(columns)
        writer.writerows(display_row(row, "") for row in rows)


def find_logs(pattern):
    directory = Path(pattern)
    if directory.is_dir():
        candidates = (
            path for path in directory.iterdir()
            if path.suffix.lower() in (".txt", ".log") and path.name.lower() != "readme.txt"
        )
    else:
        candidates = map(Path, glob.glob(pattern, recursive=True))
    return sorted(path for path in candidates if path.is_file())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", help="directory of .log/.txt files or a quoted glob")
    parser.add_argument("--csv", type=Path, default=Path("run_summary.csv"),
                        help="per-run CSV path (default: run_summary.csv), with totals beside it")
    parser.add_argument("--plow-width-mm", type=plow_width, default=DEFAULT_PLOW_WIDTH_MM)
    args = parser.parse_args()
    totals_csv = args.csv.with_name(f"{args.csv.stem}_totals{args.csv.suffix}")
    outputs = {args.csv.resolve(), totals_csv.resolve()}
    try:
        paths = find_logs(args.logs)
        if any(path.resolve() in outputs for path in paths):
            parser.error("CSV output paths must differ from the matched log files")
        if not paths:
            parser.error(f"no logs found for {args.logs!r}")
        rows = [summarize_run(path, args.plow_width_mm) for path in paths]
        totals = grouped_totals(rows)
        write_csv(args.csv, RunSummary._fields, rows)
        write_csv(totals_csv, TOTAL_COLUMNS, totals)
    except OSError as error:
        parser.error(str(error))
    print_markdown(RunSummary._fields, rows)
    print("\n### Placement totals\n")
    print_markdown(TOTAL_COLUMNS, totals)


if __name__ == "__main__":
    main()
