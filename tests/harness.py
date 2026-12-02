"""harness.py — 在仿真里原样运行 src/ 下的脚本。"""

import contextlib
import importlib
import io
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(os.path.dirname(HERE), "src")
for p in (os.path.join(HERE, "mock"), HERE, SRC):
    if p not in sys.path:
        sys.path.insert(0, p)

PROJECT_MODULES = ("arming", "boundary", "config", "hardware", "common", "edge", "fsm", "sensing",
                   "mission", "demo_edge", "calibrate_marker", "learned_capture",
                   "contact_inference", "contact_weights", "probe_tap_shadow",
                   "tap_probe_weights", "contact_features", "probe_new_hw", "demo_display")

# 仿真里陀螺仪读值的符号是确定的（sim.gyro_angle() 与 DriveBase 同号）= 实机已实测过符号。
# 实机 config 里 GYRO_POSITIVE_DIRECTION 仍是 None，mission 会因此直接报错 —— 那是刻意的，
# 不允许"没实测就默认 +1"。所以在仿真里统一补成 1.0，个别用例可覆盖回 None 来验证报错。
SIM_DEFAULTS = {"GYRO_POSITIVE_DIRECTION": 1.0}


def fresh_config(**overrides):
    for m in PROJECT_MODULES:
        sys.modules.pop(m, None)
    cfg = importlib.import_module("config")
    for k, v in dict(SIM_DEFAULTS, **overrides).items():
        if not hasattr(cfg, k):
            raise AttributeError("config has no " + k)
        setattr(cfg, k, v)
    if "GRID_TURN_BIAS_COMPENSATION_DEG" not in overrides:
        cfg.GRID_TURN_BIAS_COMPENSATION_DEG = cfg.turn_bias_compensation()
    return cfg


def press_right(t0=100, t1=300):
    from pybricks.parameters import Button
    return [(t0, t1, Button.RIGHT)]


def run_script(name, sim, seed=0, quiet=True, allow_timeout=False, **overrides):
    """新建 sim 后调用：重新 import config（施加覆盖）再 import 脚本（脚本末尾 run_task 会跑完）。
    返回 (stdout 文本, sim)。"""
    import sim as simmod
    simmod.SIM_HOLDER.sim = sim
    if name == "mission":
        sim.free_reads_until_reset = True     # arming checks: see Sim.free_read()
    # Existing desktop fixtures use the geometry and route from before lab1203.
    calibration = dict(BLACK_REFLECTION=simmod.FLOOR["refl"], WHITE_REFLECTION=simmod.WHITE["refl"],
                       LAB_PROFILE="legacy", GRID_REPLAN_BLOCKED_LANES=False, GRID_PASSES=2,
                       OBJ_LEAD_MM=100, PLOW_FRONT_MM=143, ARENA_DIAG_MM=1580,
                       ARENA_INTERIOR_W_MM=1236, ARENA_INTERIOR_H_MM=723,
                       SENSE_MODE="reflection", COLOR_CONFIRMED=True)
    calibration.update(overrides)
    cfg = fresh_config(**calibration)
    # The sim's right spot sees the same RGB surfaces as the left one. Mirror the
    # left RGB calibration unless a test sets the right side (this is what
    # sensing.py did when RIGHT_* were None; the arming gate now requires them).
    if "RIGHT_SIGNATURES" not in calibration:
        cfg.RIGHT_SIGNATURES = cfg.SIGNATURES
    if "RIGHT_RGB_EDGE_BRIGHT" not in calibration:
        cfg.RIGHT_RGB_EDGE_BRIGHT = cfg.RGB_EDGE_BRIGHT
    # The sim calibration is current for the sim hardware.
    for key in ("RGB_CAL_REV", "RIGHT_RGB_CAL_REV"):
        if key not in calibration:
            setattr(cfg, key, cfg.HARDWARE_REV)
    random.seed(seed)
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        try:
            importlib.import_module(name)
        except simmod.SimTimeout:
            if not allow_timeout:
                raise
            print("(sim timeout)")
    out = buf.getvalue()
    if not quiet:
        print(out)
    return out, sim
