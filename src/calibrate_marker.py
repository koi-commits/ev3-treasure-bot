r"""
calibrate_marker.py — 终点色标标定（RGB 单模式）。不驱动电机。

    pbrun.cmd src\calibrate_marker.py

每个表面：把车放上去，按 RIGHT；采样期间**用手把车在该表面上慢慢前后/左右挪动 1–2 cm**，
让样本覆盖真实行驶时的轻微变化（光斑位置、车身晃动）。
  1. FLOOR   黑色场地
  2. WHITE   白色边界
  3. FINISH  终点色标（必须是最终比赛用的那块色标，放在比赛场地上）
  4. EXTRA   可选：其他会出现在地面的颜色（例如第二种色标/胶带）。不需要就等超时跳过。

每个表面只采 RGB；标定右光斑时设 CALIBRATION_SPOT = "right"。红纸采样须避开白色数字。
最后打印：每个表面统计、PASS/FAIL、可直接粘贴进 config.py 的 SENSE_MODE/RGB_EDGE_BRIGHT/SIGNATURES。
然后进入 LIVE 模式：只读 rgb()，屏幕实时显示分类结果，手推小车跨过各表面检查。CENTER 结束。
"""

import config
from calib import analyze
from common import log, wait_button_or_timeout
from fsm import BoxClassifier, Debounce, features, signature_from_dict
from hardware import color, color_right, ev3

from pybricks.parameters import Color
from pybricks.tools import run_task, wait

RGB_N = 40
CALIBRATION_SPOT = "left"
SURFACES = (("floor", 60000), ("white", 60000), ("finish", 60000), ("extra", 15000))


async def sample(sensor, name):
    rgbs = []
    for _ in range(RGB_N):
        rgbs.append(await sensor.rgb())
        await wait(config.SAMPLE_PERIOD_MS)
    br = [features(s)[3] for s in rgbs]
    m = tuple(sum(s[i] for s in rgbs) / len(rgbs) for i in range(3))
    print("{:7s} rgb_mean=({:.1f},{:.1f},{:.1f}) bright {:.1f}..{:.1f}".format(
        name, m[0], m[1], m[2], min(br), max(br)))
    print("   raw rgb:", rgbs)
    return rgbs


async def live(sensor, clf):
    log(ev3, "LIVE (CENTER=quit)")
    deb = Debounce(config.MARKER_CONFIRM)
    n = 0
    while True:
        rgb = await sensor.rgb()
        lab, d = clf.classify(rgb)
        conf = deb.push(lab)
        n += 1
        if n % 4 == 0:
            ev3.screen.clear()
            ev3.screen.print(str(lab))
            ev3.screen.print("ok" if conf else "..")
            ev3.screen.print(str(rgb))
            print("rgb={} label={} d={:.2f} confirmed={}".format(rgb, lab, d, conf))
        ev3.light.on(Color.GREEN if lab == "floor" else Color.ORANGE if lab is None else Color.RED)
        await wait(config.SAMPLE_PERIOD_MS)


async def main():
    ev3.screen.clear()
    if CALIBRATION_SPOT not in ("left", "right"):
        raise ValueError("CALIBRATION_SPOT must be left or right")
    right = CALIBRATION_SPOT == "right"
    sensor = color_right if right else color
    if sensor is None:
        log(ev3, "S4 unavailable. Check wiring.")
        return
    log(ev3, "MARKER CAL", CALIBRATION_SPOT)
    rgb_by = {}
    for name, timeout in SURFACES:
        ev3.speaker.beep(800, 100)
        prompt = CALIBRATION_SPOT + " spot on " + name.upper()
        if name == "finish":
            prompt += " (avoid white 1)"
        pressed = await wait_button_or_timeout(ev3, timeout, prompt=prompt + ", RIGHT")
        if not pressed:
            log(ev3, "skip", name)
            continue
        log(ev3, "sampling", name)
        rgb_by[name] = await sample(sensor, name)
        ev3.speaker.beep(1200, 100)

    rep = analyze(rgb_by)
    if "finish" not in rgb_by:
        rep["ok"] = False
        rep["problems"].append("missing surface: finish")
    print("==== RESULT:", "PASS" if rep["ok"] else "FAIL", "====")
    for p in rep["problems"]:
        print("PROBLEM:", p)
    for n in rep["notes"]:
        print("note:", n)
    print("---- paste into src/config.py (section 9) ----")
    if rep["ok"]:
        for line in rep["lines"][1:]:
            if right and line.startswith(("RGB_EDGE_BRIGHT", "SIGNATURES")):
                line = "RIGHT_" + line
            print(line)
        print('{}RGB_CAL_REV = "{}"'.format("RIGHT_" if right else "", config.HARDWARE_REV))
    print("----")
    ev3.screen.clear()
    log(ev3, "PASS" if rep["ok"] else "FAIL")

    if rep["signatures"]:
        sigs = [signature_from_dict(n, rep["signatures"][n]) for n in rep["signatures"]]
        await wait(1000)
        await live(sensor, BoxClassifier(sigs))


run_task(main())
