r"""
arming.py — mission arming gate (2026-12-02 review #1).

mission.py refuses to show the RIGHT start prompt unless:
  * S3 (left colour), S4 (right colour) and S1 (touch) are present and readable,
    S1 is not already pressed and USE_TOUCH is on (checked before the prompt and
    again right after the RIGHT release);
  * the colour calibration for the active SENSE_MODE is verified for BOTH spots:
      rgb / dual : COLOR_CONFIRMED, per-side RGB_EDGE_BRIGHT and SIGNATURES
                   (RIGHT_* filled, not defaulted to the left side), floor / white /
                   finish present, threshold between floor and white brightness,
                   and RGB_CAL_REV / RIGHT_RGB_CAL_REV equal to HARDWARE_REV;
      reflection / dual : both sides' black/white reflections with contrast.

Every failed check is returned as a short line (printed on the EV3 screen and in the log).
"""

from common import aread

MIN_REFLECTION_CONTRAST = 8.0


def _mean(sig, name):
    entry = sig.get(name) if isinstance(sig, dict) else None
    if not isinstance(entry, dict):
        return None
    mean, tol = entry.get("mean"), entry.get("tol")
    if mean is None or tol is None or len(mean) != 6 or len(tol) != 6:
        return None
    return mean


def _rgb_side(cfg, tag, thr, sig, rev):
    problems = []
    if thr is None:
        problems.append(tag + " RGB threshold missing")
    if sig is None:
        if rev != cfg.HARDWARE_REV:
            problems.append(tag + " RGB CAL_REV not " + str(cfg.HARDWARE_REV))
        problems.append(tag + " signatures missing")
        return problems
    means = {}
    for name in ("floor", "white", cfg.FINISH_LABEL):
        means[name] = _mean(sig, name)
        if means[name] is None:
            problems.append(tag + " signature bad: " + name)
    floor, white = means["floor"], means["white"]
    if thr is not None and floor is not None and white is not None:
        if not floor[3] < thr < white[3]:
            problems.append(tag + " threshold not between floor/white")
    if rev != cfg.HARDWARE_REV:
        # Re-review #3: staleness is an explicit revision written by the
        # calibration scripts, not a match against historical values.
        problems.append(tag + " RGB CAL_REV not " + str(cfg.HARDWARE_REV))
    return problems


def calibration_problems(cfg):
    """Config-only checks. Returns a list of short failure lines (empty = OK)."""
    problems = []
    mode = cfg.SENSE_MODE
    if mode not in ("reflection", "rgb", "dual"):
        return ["SENSE_MODE unknown: " + str(mode)]
    if not cfg.COLOR_CONFIRMED:
        problems.append("COLOR_CONFIRMED is False")
    if not cfg.USE_RIGHT_SENSOR:
        problems.append("USE_RIGHT_SENSOR is False")
    if mode in ("rgb", "dual"):
        problems += _rgb_side(cfg, "S3", cfg.RGB_EDGE_BRIGHT, cfg.SIGNATURES, cfg.RGB_CAL_REV)
        problems += _rgb_side(cfg, "S4", cfg.RIGHT_RGB_EDGE_BRIGHT, cfg.RIGHT_SIGNATURES,
                              cfg.RIGHT_RGB_CAL_REV)
    if mode in ("reflection", "dual"):
        for tag, black, white in (("S3", cfg.BLACK_REFLECTION, cfg.WHITE_REFLECTION),
                                  ("S4", cfg.RIGHT_BLACK_REFLECTION, cfg.RIGHT_WHITE_REFLECTION)):
            if black is None or white is None:
                problems.append(tag + " reflection calib missing")
            elif white - black < MIN_REFLECTION_CONTRAST:
                problems.append(tag + " reflection contrast low")
    return problems


async def _readable(sensor, mode):
    try:
        if mode == "reflection":
            v = await aread(sensor.reflection())
        else:
            v = await aread(sensor.rgb())
        return v is not None
    except Exception:
        return False


async def sensor_problems(cfg, color, color_right, touch, read_colour=True):
    """Presence/readability checks (one read per sensor, in the SENSE_MODE the
    mission uses). read_colour=False checks the touch sensor and presence only."""
    problems = []
    if color is None:
        problems.append("S3 colour sensor missing")
    elif read_colour and not await _readable(color, cfg.SENSE_MODE):
        problems.append("S3 colour sensor not readable")
    if color_right is None:
        problems.append("S4 colour sensor missing")
    elif read_colour and not await _readable(color_right, cfg.SENSE_MODE):
        problems.append("S4 colour sensor not readable")
    if not cfg.USE_TOUCH:
        problems.append("USE_TOUCH is False")
    if touch is None:
        problems.append("S1 touch sensor missing")
    else:
        try:
            pressed = await aread(touch.pressed())
        except Exception:
            pressed = None
        if pressed is None:
            problems.append("S1 touch sensor not readable")
        elif pressed:
            problems.append("S1 pressed at start (stuck/tyre)")
    return problems
