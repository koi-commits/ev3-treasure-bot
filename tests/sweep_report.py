"""sweep_report.py - generality report for the treasure search (full mode).

    python tests/sweep_report.py [--seeds 50] [--json out.json] [--logs DIR]
                                 [--placements centre,near_edge,corner] [KEY=VALUE ...]

Tyre and red marker are placed ANYWHERE, split by tyre placement:
  centre     tyre centre >= 150 mm from every line
  near_edge  tyre centre 40-100 mm from one line, >= 150 mm from the others
  corner     tyre centre 40-100 mm from two lines
The 150 mm red paper lies on a random wall at a random position along it (corners
included). The robot starts anywhere >= 150 mm inside, random heading. Each seed
also draws a wheel-diameter and an axle-track calibration error, each uniform in +-3 %
(no gyro: heading comes from wheel odometry), a random slip of sd 1 % on every in-place
turn, and a heading random walk of 0.5 deg per sqrt(100 mm) while pushing the tyre
(round-3 default noise). --odo-scale fixes both scale errors instead.

Ground truth only (the controller never sees it):
  delivered      tyre centre on the inside part of the paper and not out
  pushed_out     tyre centre beyond the outer edge of the white line
  never_touched  robot never moved the tyre at all
  robot_out      both wheels beyond the white line at the same instant
  time           median mission time (all runs / delivered runs)
KEY=VALUE overrides src/config.py (python literal), e.g. LANE_SPACING_MM=80.
"""
import argparse
import ast
import json
import math
import os
import random
import sys
from multiprocessing import Pool

HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (os.path.join(HERE, "mock"), HERE, os.path.join(HERE, "..", "src")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import config as _cfg  # noqa: E402

from sim import LAB_ARENA  # noqa: E402

AW, AH = LAB_ARENA
TIRE_R = float(_cfg.TIRE_RADIUS_MM)      # 33.5 mm: flat LEGO tyre 67 mm
MARKER_SIDE = float(_cfg.MARKER_SIDE_MM)   # paper side; set the measured size in src/config.py
PLACEMENTS = ("centre", "near_edge", "corner")
BASE = 51000
GEOM_MODE = "lab"                        # "lab": measured plow (tests/sim.py LAB_GEOMETRY); "config": src/config.py
ODO_SCALE = None                         # --odo-scale: fixed wheel/axle scale error for drift regressions
ODO_RANGE = 0.03                         # per-run wheel / axle scale error, uniform +-3 % (round 3 default)
CARRY_WALK = 0.5                         # heading random walk while pushing the tyre, deg per sqrt(100 mm)
TURN_SLIP = 0.01                         # random slip per in-place turn (sd, fraction of the turn)


# CLI defaults for new full-mission sweeps. Low-level Sim fixtures keep
# explicit legacy behaviour so archived regressions remain replayable.
SIM_MODELS = {
    "lab1203": dict(lab_rgb=True, lab_touch=True, turn_model="lab1203",
                    touch_half_mm=25, touch_slip_prob=0.0,
                    touch_release_prob=0.0, touch_oblique=True),
    "legacy": dict(lab_rgb=False, lab_touch=False, turn_model="legacy",
                   touch_half_mm=20, touch_slip_prob=0.5,
                   touch_release_prob=1.0, touch_oblique=False),
}


def model_options(name, **overrides):
    options = dict(SIM_MODELS[name])
    options.update((key, value) for key, value in overrides.items() if value is not None)
    return options


def _tyre(rng, placement, width, height):
    if placement == "centre":
        return rng.uniform(150, width - 150), rng.uniform(150, height - 150)
    if placement == "near_edge":
        d = rng.uniform(40, 100)
        side = rng.randint(0, 3)
        if side == 0:
            return rng.uniform(150, width - 150), d
        if side == 1:
            return rng.uniform(150, width - 150), height - d
        if side == 2:
            return d, rng.uniform(150, height - 150)
        return width - d, rng.uniform(150, height - 150)
    dx, dy = rng.uniform(40, 100), rng.uniform(40, 100)
    return (dx if rng.random() < 0.5 else width - dx), (dy if rng.random() < 0.5 else height - dy)


def scenario(seed, placement, arena=LAB_ARENA, paper="wall"):
    """Deterministic scenario for (seed, placement): start, tyre, marker, odometry error."""
    from sim import RED_MARK, rect_arena_marker
    width, height = arena
    rng = random.Random(BASE + 1000 * PLACEMENTS.index(placement) + seed)
    while True:
        start = (rng.uniform(150, width - 150), rng.uniform(150, height - 150),
                 rng.uniform(0, 2 * math.pi))
        if paper == "interior":
            half = MARKER_SIDE / 2.0
            x = rng.uniform(half, width - half)
            y = rng.uniform(half, height - half)
            mk = (x - half, y - half, x + half, y + half, RED_MARK)
        else:
            where = rng.choice(["right", "top", "left", "bottom"])
            length = height if where in ("right", "left") else width
            along = rng.uniform(MARKER_SIDE / 2.0, length - MARKER_SIDE / 2.0)
            offset = rng.uniform(-MARKER_SIDE / 4.0, MARKER_SIDE / 4.0)
            if paper == "inside-wall":
                # Reference the inner edge of the tape for placement.
                mk = rect_arena_marker(width, height, where, side_mm=MARKER_SIDE,
                                       offset=MARKER_SIDE / 2.0, along=along, band=0.0)
            else:
                mk = rect_arena_marker(width, height, where, side_mm=MARKER_SIDE, offset=offset, along=along)
        tx, ty = _tyre(rng, placement, width, height)
        mx, my = (mk[0] + mk[2]) / 2.0, (mk[1] + mk[3]) / 2.0
        # Physically distinct: the tyre is not on the paper and not under the robot.
        if math.hypot(tx - mx, ty - my) < MARKER_SIDE / 2.0 + TIRE_R + 60:
            continue
        if math.hypot(tx - start[0], ty - start[1]) < 230:
            continue
        break
    odo = dict(odo_dist_scale=1.0 + rng.uniform(-1.0, 1.0) * ODO_RANGE,
               odo_turn_scale=1.0 + rng.uniform(-1.0, 1.0) * ODO_RANGE,
               turn_slip_sd=TURN_SLIP, carry_walk_deg=CARRY_WALK)
    tyre = {"x": tx, "y": ty, "r": TIRE_R, "load": 20}
    return start, tyre, mk, odo


def run_one(args, arena=LAB_ARENA, lab_calibration=True):
    width, height = arena
    seed, placement, overrides, log_dir = args[:4]
    geom_mode = args[6] if len(args) > 6 else GEOM_MODE
    slip = args[4] if len(args) > 4 else TURN_SLIP          # per call: no module state
    odo_scale = args[5] if len(args) > 5 else ODO_SCALE
    paper = args[7] if len(args) > 7 else "wall"
    ablation = args[8] if len(args) > 8 else None
    use_profile = len(args) > 9 and args[9]
    demo_delay = args[10] if len(args) > 10 else None
    lab_rgb = len(args) > 12 and args[12]
    sim_options = args[13] if len(args) > 13 else {}
    import evaluate as E
    from diagnostics_v3 import Diagnostics
    from harness import press_right, run_script
    from sim import LAB_TURN_BIAS_DEG, PRINTED_RED_MARK, Sim
    start, tyre, mk, odo = scenario(seed, placement, arena, paper)
    odo.update(turn_slip_sd=slip, lab_turns=lab_calibration)
    if ablation is not None:
        # Keep Group A's scenarios, before the printed marker was modeled.
        odo.update(lab_turns="a" in ablation, right_gain="c" in ablation,
                   turn_bias=LAB_TURN_BIAS_DEG if "b" in ablation else 0.0)
    elif lab_calibration:
        mk = (*mk[:4], PRINTED_RED_MARK)
    if odo_scale is not None:
        odo["odo_dist_scale"] = odo["odo_turn_scale"] = odo_scale
    inside = E.marker_inside_rect(mk, width, height)
    geom = None
    lab = {}
    if geom_mode == "lab":
        from sim import LAB_GEOMETRY, lab_geom
        geom = lab_geom()
        lab = dict(LAB_GEOMETRY)
    s = Sim(W=width, H=height, start=start, seed=seed, buttons=press_right(), markers=[mk],
            objects=[tyre], max_ms=910000, geom=geom, lab_touch=len(args) > 11 and args[11],
            lab_rgb=lab_rgb, **odo, **sim_options)
    if demo_delay is not None:
        s.demo_frame_cost_ms = demo_delay
    diag = Diagnostics(s)
    track = []

    def hook(sim):
        diag.step(sim)
        if int(sim.t) % 100 == 0:
            o = sim.objects[0]
            track.append((round(sim.x), round(sim.y), round(o["x"]), round(o["y"])))
    s.step_hook = hook
    c = E.rgb_cfg(MISSION_MODE="full", MISSION_MAX_MS=900000)
    if ablation is not None:
        c.update(WHEEL_DIAMETER_MM=55.5, AXLE_TRACK_MM=104.0, MARKER_WHITE_BRIDGE_MM=0.0)
        if "a" not in ablation:
            c.update(TURN_RATE=150, TURN_ACCEL=750)
        if "c" not in ablation:
            c.update(RIGHT_BLACK_REFLECTION=3.3, RIGHT_WHITE_REFLECTION=33.2)
        if "d" in ablation:
            c["SENSE_MODE"] = "dual"
        if "f" not in ablation:
            c.update(GRID_TURN_RETREAT_MM=240.0, GRID_BLIND_RETREAT_MM=float("inf"))
        # Item e is an identity in full grid mode, which never uses the
        # edge follower's right guard. Guard invalidation remains enabled.
    elif use_profile:
        c.update(LAB_PROFILE=_cfg.LAB_PROFILE, SENSE_MODE=_cfg.SENSE_MODE,
                 GRID_REPLAN_BLOCKED_LANES=_cfg.GRID_REPLAN_BLOCKED_LANES,
                 GRID_PASSES=_cfg.GRID_PASSES, ARENA_DIAG_MM=_cfg.ARENA_DIAG_MM)
    elif lab_calibration:
        # Historical direct-call regression fixtures.
        c["SENSE_MODE"] = "dual"
    else:
        # Keep pre-lab behavior for regression fixtures whose exact trajectories
        # were pinned with the original DriveBase mock and RGB sample timing.
        c.update(TURN_RATE=150, TURN_ACCEL=750, WHEEL_DIAMETER_MM=55.5,
                 AXLE_TRACK_MM=104.0, GRID_TURN_RETREAT_MM=240.0, GRID_BLIND_RETREAT_MM=float("inf"))
    c.update(E.SIM_GEOM, ARENA_INTERIOR_W_MM=width, ARENA_INTERIOR_H_MM=height)
    c.update(lab)
    if lab_rgb:
        c.update(SIGNATURES=_cfg.SIGNATURES, RIGHT_SIGNATURES=_cfg.RIGHT_SIGNATURES,
                 RGB_EDGE_BRIGHT=_cfg.RGB_EDGE_BRIGHT, RIGHT_RGB_EDGE_BRIGHT=_cfg.RIGHT_RGB_EDGE_BRIGHT)
    c.update(overrides)
    out, s = run_script("mission", s, seed=seed, allow_timeout=True, **c)
    o = s.objects[0]
    mission = getattr(sys.modules.get("mission"), "ctx", None)
    end_phase = getattr(mission, "phase", None)
    res = [l for l in out.splitlines() if l.startswith("result:")]
    delivered = (inside[0] <= o["x"] <= inside[2] and inside[1] <= o["y"] <= inside[3]
                 and not o["out"])
    # MARKER_SIDE_MM criterion: tyre centre anywhere on the paper square (the part
    # over the line included), tyre not out; and a 15 mm near-miss of the inside part.
    on_paper = (mk[0] <= o["x"] <= mk[2] and mk[1] <= o["y"] <= mk[3]) and not o["out"]
    gap = max(inside[0] - o["x"], 0.0, o["x"] - inside[2]) + max(inside[1] - o["y"], 0.0, o["y"] - inside[3])
    near_miss = (not delivered) and gap <= 15.0 and not o["out"]
    r = dict(seed=seed, placement=placement, result=res[0][8:] if res else "(no result)",
             delivered=delivered, on_paper=on_paper, near_miss=near_miss, miss_mm=round(gap, 1),
             pushed_out=bool(o["out"]),
             never_touched="first_push_t" not in o,
             sweep_stop_rule=getattr(mission, "sweep_stop_rule", None),
             seated="captured_t" in o, end_phase=end_phase, robot_out=bool(s.robot_out), wheel_beyond=bool(s.wheel_max_out > s.band),
             t=s.t / 1000.0, coverage=diag.result()["coverage"],
             coverage_grid=diag.result()["coverage_grid"],
             path_sig=hash(tuple(track)),
             robot_out_phase=diag.robot_out_phase,
             object_out_phase=diag.object_phases.get(0),
             tyre0=(round(tyre["x"]), round(tyre["y"])), tyre_end=(round(o["x"]), round(o["y"])),
             start=(round(start[0]), round(start[1]), round(math.degrees(start[2]))),
             marker=[round(v, 1) for v in mk[:4]],
             err=math.hypot(o["x"] - (inside[0] + inside[2]) / 2, o["y"] - (inside[1] + inside[3]) / 2))
    if demo_delay is not None:
        from demo_display import TONES
        names = {hz: name for name, hz in TONES.items()}
        r["demo"] = dict(frames=len(s.demo_frames), states=sorted(set(s.demo_frames)),
                         lines=s.demo_lines, tones=[names[hz] for _, hz in s.beeps if hz in names],
                         io_ms=s.demo_io_ms)
    if log_dir:
        name = os.path.join(log_dir, "%s_%02d.log" % (placement, seed))
        with open(name, "w") as f:
            f.write(out)
            # Ground-truth sidecar for tools/plot_run.py (never read by the robot).
            f.write("@TRUTH arena %d %d\n" % (width, height))
            f.write("@TRUTH marker %.1f %.1f %.1f %.1f\n" % tuple(mk[:4]))
            f.write("@TRUTH start %.1f %.1f %.4f\n" % start)
            f.write("@TRUTH tyre0 %.1f %.1f\n" % (tyre["x"], tyre["y"]))
            f.write("@TRUTH tyre_end %.1f %.1f %d\n" % (o["x"], o["y"], int(o["out"])))
            for p in track[::5]:
                f.write("@TRUTH path %d %d %d %d\n" % p)
    return r


def summarize(runs):
    n = len(runs)
    k = lambda key: sum(1 for r in runs if r[key])
    ts = sorted(r["t"] for r in runs)
    td = sorted(r["t"] for r in runs if r["delivered"])
    med = lambda v: v[len(v) // 2] if v else float("nan")
    return dict(n=n, delivered=k("delivered"), pushed_out=k("pushed_out"),
                never_touched=k("never_touched"), robot_out=k("robot_out"),
                wheel_beyond=k("wheel_beyond"),
                median_t=med(ts), median_t_delivered=med(td),
                coverage=sum(r["coverage"] for r in runs) / n if n else 0.0)


def _count(runs, pred):
    return sum(1 for r in runs if pred(r))


def _phases(runs, key):
    c = {}
    for r in runs:
        ph = r.get(key)
        if ph is not None:
            c[ph] = c.get(ph, 0) + 1
    return ", ".join("%s %d" % (k, v) for k, v in sorted(c.items(), key=lambda kv: -kv[1])) or "-"


def breakdown(runs, places):
    """Failure breakdown under the table (same runs)."""
    lines = ["| placement | tyre pushed out, by phase | robot left arena, by phase | claimed DELIVERED, "
             "not on paper | DELIVERY_UNCONFIRMED | marker never found | delivered: strict / "
             "paper square / +near miss <= 15 mm |",
             "|---|---|---|---|---|---|---|"]
    for p in list(places) + ["all"]:
        rr = runs if p == "all" else [r for r in runs if r["placement"] == p]
        lines.append("| %s | %s | %s | %d | %d | %d | %d / %d / %d |" % (
            p, _phases([r for r in rr if r["pushed_out"]], "object_out_phase"),
            _phases([r for r in rr if r["robot_out"]], "robot_out_phase"),
            _count(rr, lambda r: r["result"].startswith("DELIVERED") and not r["delivered"]),
            _count(rr, lambda r: "UNCONFIRMED" in r["result"]),
            _count(rr, lambda r: "marker not found" in r["result"]),
            _count(rr, lambda r: r["delivered"]), _count(rr, lambda r: r.get("on_paper")),
            _count(rr, lambda r: r["delivered"] or r.get("near_miss"))))
    return "\n".join(lines)


BUCKETS = ("delivered (strict)", "delivered (within MARKER_SIDE_MM)", "delivery unconfirmed",
           "false delivered", "tyre pushed out", "robot left arena",
           "tyre lost and never recaptured", "marker never found", "timeout", "crash/exception",
           "other")


def outcome(r):
    """Exactly one bucket per run (safety first, then delivery, then the rest).
    Returns (bucket, detail)."""
    res = r["result"]
    if r["robot_out"]:
        return "robot left arena", r.get("robot_out_phase")
    if res.startswith("(no result)") or res.startswith("ERROR"):
        return "crash/exception", None
    if r["pushed_out"]:
        return "tyre pushed out", r.get("object_out_phase")
    if r["delivered"]:
        return "delivered (strict)", None
    if r.get("on_paper"):
        return "delivered (within MARKER_SIDE_MM)", None
    if "UNCONFIRMED" in res:
        return "delivery unconfirmed", None
    if res.startswith("DELIVERED"):
        return "false delivered", None
    if "marker not found" in res:
        return "marker never found", None
    if "timeout" in res:
        return "timeout", r.get("end_phase")
    if r.get("seated") and "object not found" in res:
        return "tyre lost and never recaptured", None
    return "other", res[:24]


def other_outcome(r):
    """Exactly one terminal cause for each run previously counted as other."""
    result = r["result"]
    phase = r.get("end_phase") or "unknown"
    if "boundary/map disagreement" in result:
        return "boundary / map disagreement", phase, "white observation exceeds map tolerance"
    if "needs a fresh line anchor" in result or "needs a trusted pose" in result:
        return "pose untrusted", phase, result
    if result.startswith("FAIL localize"):
        rules = {"FAIL localize": "localization attempts exhausted",
                 "FAIL localize unsafe traverse": "traverse travel, stall or swept-wheel guard",
                 "FAIL localize no safe retry": "no verified inward retreat for another survey",
                 "FAIL localize no safe tyre retreat": "reverse release fails rear or footprint guard"}
        return "localization failed", phase, rules.get(result, result)
    if "object not found" in result:
        rule = r.get("sweep_stop_rule")
        if rule is not None:
            name = "retreat limit" if "limit" in rule else "blocked lane change"
            return name, phase, rule
        if "sweep_stop_rule" not in r and phase == "lane_change":
            return "legacy sweep ended", phase, "terminal lane rule was not recorded"
        name = "sweep finished without touch" if r["never_touched"] else "contact without capture"
        return name, phase, "available sweep passes exhausted"
    return "other mission result", phase, result


def other_table(runs):
    from collections import Counter
    counts = Counter(other_outcome(r) for r in runs if outcome(r)[0] == "other")
    lines = ["| former other outcome | phase | terminal rule | runs |", "|---|---|---|---:|"]
    for (name, phase, rule), n in sorted(counts.items()):
        lines.append("| %s | %s | %s | %d |" % (name, phase, rule, n))
    lines.append("| **Total** | | | %d |" % sum(counts.values()))
    return "\n".join(lines)


def outcome_table(runs, places):
    cols = list(places) + ["all"]
    counts = dict((b, dict((c, 0) for c in cols)) for b in BUCKETS)
    detail = dict((b, {}) for b in BUCKETS)
    for r in runs:
        b, d = outcome(r)
        counts[b][r["placement"]] += 1
        counts[b]["all"] += 1
        if d:
            detail[b][d] = detail[b].get(d, 0) + 1
    lines = ["| outcome | " + " | ".join(cols) + " | detail |",
             "|---|" + "---|" * (len(cols) + 1)]
    for b in BUCKETS:
        det = ", ".join("%s %d" % kv for kv in sorted(detail[b].items(), key=lambda kv: -kv[1]))
        lines.append("| %s | %s | %s |" % (b, " | ".join(str(counts[b][c]) for c in cols), det))
    lines.append("| **sum** | %s | |" % " | ".join(
        str(sum(counts[b][c] for b in BUCKETS)) for c in cols))
    return "\n".join(lines)


def table(summaries):
    lines = ["| placement | n | delivered | tyre pushed out | tyre never touched | robot left arena "
             "| single wheel beyond the line | median time (all / delivered) | sim coverage |",
             "|---|---|---|---|---|---|---|---|---|"]
    for name, s in summaries:
        lines.append("| %s | %d | **%d** | %d | %d | %d | %d | %.0f / %.0f s | %.0f%% |" % (
            name, s["n"], s["delivered"], s["pushed_out"], s["never_touched"], s["robot_out"],
            s["wheel_beyond"],
            s["median_t"], s["median_t_delivered"], 100 * s["coverage"]))
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=50)
    ap.add_argument("--json")
    ap.add_argument("--logs")
    ap.add_argument("--demo-delay-ms", type=int, choices=(0, 30),
                    help="record presentation metrics and model screen I/O time at stops")
    ap.add_argument("--sim-model", choices=SIM_MODELS,
                    help="sensor, contact and physical turn profile (default: lab1203; ablations: legacy)")
    ap.add_argument("--lab-rgb", action=argparse.BooleanOptionalAction, help="use 12-03 RGB surfaces")
    ap.add_argument("--lab-touch", action=argparse.BooleanOptionalAction, help="use the plow contact model")
    ap.add_argument("--turn-model", choices=("lab1203", "legacy"),
                    help="override physical per-run CCW bias or historical fixed CW bias")
    ap.add_argument("--touch-half-mm", type=float, choices=(10, 20, 25, 40, 60))
    ap.add_argument("--touch-slip", type=float, choices=(0.5, 0.1, 0.0))
    ap.add_argument("--touch-release", type=float, choices=(1.0, 0.5, 0.0))
    ap.add_argument("--touch-oblique", action=argparse.BooleanOptionalAction,
                    help="allow an arm-switch signal on a glancing hit")
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 1)
    ap.add_argument("--placements", default=",".join(PLACEMENTS))
    ap.add_argument("--odo-scale", type=float, default=None,
                    help="fix both odometry scale errors (e.g. 0.95 = encoders read 5%% short)")
    ap.add_argument("--offset", type=int, default=0,
                    help="first seed; 50 = the held-out set (seeds 50-99), never used for tuning")
    ap.add_argument("--geom", choices=("lab", "config"), default=GEOM_MODE,
                    help="plow geometry: measured lab values (default) or src/config.py")
    ap.add_argument("--paper", choices=("wall", "interior", "inside-wall"), default="wall",
                    help="sample paper across the tape, anywhere inside, or inside touching the tape")
    ap.add_argument("--slip", type=float, default=TURN_SLIP,
                    help="sd of the random slip per in-place turn (fraction), default 0.01")
    ap.add_argument("--ablation", choices=("baseline", "a", "b", "c", "d", "e", "f",
                                          "ab", "abc", "abcd", "abcde", "abcdef"),
                    help="Group A calibration ablation, using the original unprinted paper")
    ap.add_argument("overrides", nargs="*")
    a = ap.parse_args()
    ov = {}
    for kv in a.overrides:
        k, v = kv.split("=", 1)
        ov[k] = ast.literal_eval(v)
    if a.logs:
        os.makedirs(a.logs, exist_ok=True)
    places = a.placements.split(",")
    ablation = "" if a.ablation == "baseline" else a.ablation
    model = a.sim_model or ("legacy" if ablation is not None else "lab1203")
    sim_options = model_options(model, lab_touch=a.lab_touch, lab_rgb=a.lab_rgb,
                                turn_model=a.turn_model, touch_half_mm=a.touch_half_mm,
                                touch_slip_prob=a.touch_slip, touch_release_prob=a.touch_release,
                                touch_oblique=a.touch_oblique)
    lab_touch = sim_options.pop("lab_touch")
    lab_rgb = sim_options.pop("lab_rgb")
    jobs = [(s, p, ov, a.logs, a.slip, a.odo_scale, a.geom, a.paper, ablation, True,
             a.demo_delay_ms, lab_touch, lab_rgb, sim_options) for p in places
            for s in range(a.offset, a.offset + a.seeds)]
    if a.jobs > 1:
        with Pool(a.jobs) as pool:
            runs = pool.map(run_one, jobs, chunksize=1)
    else:
        runs = [run_one(j) for j in jobs]
    sums = [(p, summarize([r for r in runs if r["placement"] == p])) for p in places]
    sums.append(("all", summarize(runs)))
    print(table(sums))
    print()
    print(breakdown(runs, places))
    print()
    print(outcome_table(runs, places))
    print()
    print(other_table(runs))
    print()
    for p in places:
        bad = [r for r in runs if r["placement"] == p and not r["delivered"]]
        print("- %s failures: %s" % (p, ", ".join(
            "%d:%s%s%s" % (r["seed"], "OUT " if r["pushed_out"] else "",
                           "UNTOUCHED " if r["never_touched"] else "", r["result"][:28])
            for r in bad)))
    if a.json:
        with open(a.json, "w") as f:
            json.dump(dict(overrides=ov, paper=a.paper, summary=dict(sums), runs=runs), f, indent=1)


if __name__ == "__main__":
    main()
