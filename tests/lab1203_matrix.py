"""Paired lab1203 turn-factor experiment and push-plate screen.

Emit one JSON row per (placement, seed, scale). Run a design with
`python tests/lab1203_matrix.py f0000`, or shard it with --shard and --shards.
"""
import argparse
from itertools import product
import json
from multiprocessing import Pool

import sweep_report as sweep

SCALES = (None, None, .90, .95, 1.00, 1.05, 1.10)
TURN_FACTORS = {
    "f%d%d%d%d" % levels: levels for levels in product((0, 1), repeat=4)
}
# The first and last corners reproduce the prior 86 and 13 baseline.
BRIDGES = {
    "b000": (0, 0, 0, 1), "b010": (0, 1, 0, 1),
    "b011": (0, 1, 1, 1), "b100": (1, 0, 0, 1), "b111": (1, 1, 1, 1),
}
# Screen both mechanical endpoints at every width. Cross intermediate levels
# across widths for slope estimates without claiming a full-factor interaction.
PLOW_LEVELS = (
    (10, .5, 1, False), (25, .5, 1, False), (40, .5, 1, False), (60, .5, 1, False),
    (10, 0, 0, True), (25, 0, 0, True), (40, 0, 0, True), (60, 0, 0, True),
    (10, .1, .5, True), (25, .1, .5, False), (40, .1, .5, True), (60, .1, .5, False),
    (10, .5, 0, True), (25, 0, .5, True), (40, .5, .5, False), (60, 0, 1, True),
    (20, .5, 1, False),
)
PLOWS = {"p%02d" % index: values for index, values in enumerate(PLOW_LEVELS)}


def settings(design):
    options = {"turn_model": "legacy" if design in BRIDGES else "lab1203"}
    plow = design in PLOWS
    if plow:
        half, slip, release, oblique = PLOWS[design]
        options.update(touch_half_mm=half, touch_slip_prob=slip,
                       touch_release_prob=release, touch_oblique=oblique)
        comp, clear, lane, rgb = 0, 1, 1, 1
    else:
        comp, clear, lane, rgb = (BRIDGES if design in BRIDGES else TURN_FACTORS)[design]
    overrides = dict(TURN_BIAS_DEG=(1.35 if design in BRIDGES else .70) if comp else 0,
                     TURN_BIAS_DIR="cw" if design in BRIDGES else "ccw",
                     SQUARE_CLEAR_SINGLE_GUARD=bool(clear), GRID_LANE_SHIFT_GUARD=bool(lane),
                     CARRY_CONFIRM_STRAIGHT=False, FINISH_ROBUST=False)
    return overrides, plow, bool(rgb), options


def cases(design, full=False):
    cohorts = 2 if design in PLOWS and not full else len(SCALES)
    return [(cohort, SCALES[cohort], seed, place)
            for cohort in range(cohorts)
            for seed in (range(50, 100) if cohort == 1 else range(50))
            for place in sweep.PLACEMENTS]


def run(job):
    design, (cohort, scale, seed, place), logs = job
    overrides, plow, rgb, options = settings(design)
    result = sweep.run_one((seed, place, overrides, logs, .01, scale, "lab", "wall",
                            None, True, None, plow, rgb, options))
    return [design, cohort, seed, place, *[result[key] for key in (
        "delivered", "pushed_out", "robot_out", "robot_out_phase", "result", "seated",
        "never_touched", "t")]]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("design", choices=(*TURN_FACTORS, *BRIDGES, *PLOWS))
    parser.add_argument("--full", action="store_true", help="include fixed scales for plow designs")
    parser.add_argument("--shard", type=int, default=0)
    parser.add_argument("--shards", type=int, default=1)
    parser.add_argument("--jobs", type=int, default=2)
    args = parser.parse_args()
    if not 0 <= args.shard < args.shards:
        parser.error("shard must be in [0, shards)")
    jobs = [(args.design, case, None)
            for case in cases(args.design, args.full)[args.shard::args.shards]]
    with Pool(args.jobs) as pool:
        for result in pool.imap_unordered(run, jobs):
            print(json.dumps(result), flush=True)


if __name__ == "__main__":
    main()
