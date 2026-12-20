"""合成 E1 曲线，不导入设备模块。"""
from copy import deepcopy
import json
from pathlib import Path
import tempfile
import unittest

import axis_bias as ab


def synthetic():
    return dict(schema=1, source="synthetic", axes={
        "001": dict(range=[1840, 2160], targets=[1840, 2000, 2160],
                    bias_pos=[3]*3, bias_neg=[15]*3),
        "002": dict(range=[1975, 2175], targets=[1975, 2075, 2175],
                    bias_pos=[0]*3, bias_neg=[19]*3)})


class AxisBias(unittest.TestCase):
    def test_style_and_bounds(self):
        table = synthetic()
        for axis, pos, neg in [(1, 3, 15), (2, 0, 19)]:
            for direction, offset in [(1, pos), (-1, neg)]:
                self.assertEqual(ab.command(table, axis, 2050, direction), 2050-offset)
        self.assertEqual(ab.command(table, 2, 1975, 1), 1975)
        self.assertEqual(ab.command(table, 2, 2175, -1), 2156)
        for p in (1974, 1975, 1993, 2176, 2501, float("nan")):
            self.assertIsNone(ab.command(table, 2, p, -1))
        self.assertIsNone(ab.command(table, 0, 2050, 1))
        with self.assertRaises(ValueError):
            ab.command(table, 1, 2050, True)

    def test_round_trip_and_quantization(self):
        table = synthetic()
        curve = table["axes"]["002"]
        curve["bias_pos"] = [-3, 7, 2]
        for p in range(1975, 2176):
            q = ab.command(table, 2, p, 1)
            y = q + (-3 + .1*(q-1975) if q <= 2075 else 7 - .05*(q-2075))
            self.assertLessEqual(abs(y-p), 1)
        curve["bias_pos"] = [0, 400, 320]
        self.assertIsNone(ab.command(table, 2, 1977, 1))

    def test_file_and_invalid(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"bias.json"
            path.write_text(json.dumps(synthetic()))
            self.assertEqual(ab.load(path), synthetic())
            path.write_text('{"schema":1,"schema":2}')
            with self.assertRaises(ValueError):
                ab.load(path)
        for key, value in [("range", [1800, 2175]), ("targets", [1975, 1975, 2175]),
                           ("targets", [1975, 2175, 2075]), ("bias_neg", [0, -101, 0]),
                           ("bias_pos", [0, 0, 400]), ("bias_pos", [0, True, 0]),
                           ("bias_neg", [0, float("inf"), 0]), ("bias_pos", [0])]:
            table = deepcopy(synthetic())
            table["axes"]["002"][key] = value
            with self.assertRaises(ValueError):
                ab.validate(table)
        for bad in (None, {}, dict(schema=1, axes={}), dict(schema=1, axes={"002": {}})):
            with self.assertRaises(ValueError):
                ab.validate(bad)
