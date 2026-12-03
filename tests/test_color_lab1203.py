"""Replay the two 12-03 calibration logs through the mission's sensing path."""
import ast
import asyncio
from itertools import product
from pathlib import Path
import re
import unittest

from harness import fresh_config

LOGS = Path(__file__).resolve().parents[1] / "docs/lab-1203/logs"


def samples(side):
    text = (LOGS / ("1203-marker-%s.txt" % side)).read_text(encoding="utf-8")
    data = {label: ast.literal_eval(rows) for label, rows in re.findall(
        r"^sampling (\w+)\n[^\n]+\n   raw rgb: (\[[^\n]+\])", text, re.M)}
    data["live"] = [ast.literal_eval(row) for row in re.findall(
        r"^rgb=(\([^)]+\)) label=None d=1000000000\.00", text, re.M)]
    return data


class Spot:
    async def rgb(self):
        return self.value


class ColorLabTests(unittest.TestCase):
    def test_both_sensors_and_mixtures(self):
        asyncio.run(self.replay())

    async def replay(self):
        cfg = fresh_config()
        from sensing import Sensing
        spots = [Spot(), Spot()]
        for spot in spots:
            spot.value = (0, 0, 0)
        sensor = Sensing(spots[0], "rgb", spots[1])
        for index, side in enumerate(("left", "right")):
            data = samples(side)
            self.assertEqual([len(data[k]) for k in ("floor", "white", "finish")], [40] * 3)
            self.assertEqual(len(data["live"]), (489, 277)[index])

            async def check(rgb, expected):
                spots[index].value = rgb
                cfg.FINISH_ROBUST = False
                before = await sensor.read()
                cfg.FINISH_ROBUST = True
                after = await sensor.read()
                if index:
                    before, after = before.right, after.right
                self.assertEqual(before.white, after.white, (side, rgb))
                self.assertEqual(after.label == "finish", expected, (side, rgb))
                return after

            for label in ("floor", "white", "live", "finish"):
                for rgb in data[label]:
                    result = await check(rgb, label == "finish")
                    self.assertEqual(result.white, label == "white")
            for red, white in product(set(data["finish"]), set(data["white"])):
                for percent in (*range(1, 26), 50):
                    mixed = tuple(round((r * (100 - percent) + w * percent) / 100)
                                  for r, w in zip(red, white))
                    await check(mixed, percent <= 25)
            # Unclassified neutral samples on either side of the brightness gate.
            threshold = (cfg.RGB_EDGE_BRIGHT, cfg.RIGHT_RGB_EDGE_BRIGHT)[index]
            for gray in (int(threshold), int(threshold) + 1):
                result = await check((gray, gray, gray), False)
                self.assertEqual(result.white, gray > threshold)
