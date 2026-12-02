"""Compare the baseline, disabled, enabled, and timed sweep_report JSON files."""

import argparse
import json
from pathlib import Path


def read_runs(path):
    with path.open() as stream:
        report = json.load(stream)
    return report["summary"], {(r["placement"], r["seed"]): r for r in report["runs"]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("baseline", "disabled", "enabled", "timed"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    base_summary, baseline = read_runs(args.baseline)
    off_summary, disabled = read_runs(args.disabled)
    on_summary, enabled = read_runs(args.enabled)
    _, timed = read_runs(args.timed)
    assert baseline.keys() == disabled.keys() == enabled.keys() == timed.keys()
    assert base_summary == off_summary == on_summary

    # The timed run deliberately changes elapsed time, which can shift
    # timestamped path sampling and the controller's coverage log cadence.
    clock_dependent = {"t", "path_sig", "coverage", "coverage_grid"}
    mismatches = []
    for case, base in baseline.items():
        for label, observed, skip in (("off", disabled[case], set()),
                                      ("on", enabled[case], set()),
                                      ("30 ms", timed[case], clock_dependent)):
            changes = sorted(key for key, value in base.items()
                             if key not in skip and value != observed[key])
            if changes:
                mismatches.append((case, label, changes))

    for run in timed.values():
        demo = run["demo"]
        assert demo["frames"] >= 2 and {"ARMING", "DONE"} <= set(demo["states"])
        assert demo["io_ms"] == 30 * (demo["frames"] + len(demo["tones"]))
    assert any(run["demo"]["lines"] for run in timed.values())

    cues = {tone for run in timed.values() for tone in run["demo"]["tones"]}
    states = {state.split()[0] for run in timed.values() for state in run["demo"]["states"]}
    assert cues == {"red", "capture", "loss", "replan", "delivered"}, cues
    assert states == {"ARMING", "SWEEP", "CAPTURE", "PUSHING", "LOST-SPIRAL",
                      "RECOVER", "DELIVERING", "DONE"}, states
    case, maximum = max(timed.items(), key=lambda item: item[1]["demo"]["io_ms"])
    budget = maximum["demo"]
    print("{} cases, {}. Worst observed I/O budget: {} ms ({} LCD frames, "
          "{} tones, {} seed {}).".format(len(baseline), "all cues and states exercised",
                                         budget["io_ms"], budget["frames"], len(budget["tones"]), *case))
    for mismatch in mismatches:
        print(*mismatch)
    if mismatches:
        raise SystemExit(1)
    print("Exact sweep-report parity at zero delay. All timed outcomes and final tyre positions match.")


if __name__ == "__main__":
    main()
