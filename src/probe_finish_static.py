"""Stationary comparison at the paper centre and the edge of the white 1."""

import config
from common import wait_for_button
from hardware import color, color_right, ev3
from pybricks.tools import run_task, wait
from sensing import Sensing


SAMPLES = 5


async def main():
    original = config.FINISH_ROBUST
    try:
        for side, sensor in (("S3", color), ("S4", color_right)):
            if sensor is None:
                print("Missing", side)
                return
            for spot in ("centre", "white-1 edge"):
                await wait_for_button(ev3, prompt=side + " " + spot + " | RIGHT")
                sense = Sensing(color, "rgb", color_right)
                for robust in (False, True):
                    config.FINISH_ROBUST = robust
                    sense.reset_marker()
                    hits = whites = 0
                    for _ in range(SAMPLES):
                        left = await sense.read()
                        sample = left if side == "S3" else left.right
                        hits += sample.label == config.FINISH_LABEL
                        whites += sample.white
                        print(side, spot, "robust", robust, "rgb", sample.rgb,
                              "label", sample.label, "white", sample.white)
                        await wait(config.SAMPLE_PERIOD_MS)
                    print("FINISH_TEST", side, spot, robust, hits, "/", SAMPLES, "white", whites)
    finally:
        config.FINISH_ROBUST = original


run_task(main())
