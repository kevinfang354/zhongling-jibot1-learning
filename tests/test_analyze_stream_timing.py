import json
from pathlib import Path
import tempfile
import unittest

from tools import analyze_stream_timing as timing
from tools.analyze_endpoint import COLUMNS


class Timing(unittest.TestCase):
    def setUp(self):
        self.events = [(10, [(1, 1600, 100), (2, 1450, 100)]), (110, [(1, 1700, 100)])]
        self.data = dict(columns=COLUMNS, samples=[
            [17, "target", 1, 1600, 100], [17, "target", 2, 1450, 100],
            [110, "target", 1, 1700, 100], [800, "endpoint", 1, 1680, None],
            [805, "target", 1, 1720, 250]])

    def test_short_interval_is_not_early(self):
        rows = timing.align(self.data, self.events, "a")
        s = timing.stats(rows)
        self.assertEqual((s["targets"], s["early_ms"], s["late_ms"]), (3, 0, 7))
        self.assertEqual((s["below_duration"], s["worst"]["margin"]), (1, -7))
        self.assertIsNone(timing.stats([rows[1]])["worst"])

    def test_early_and_bad_alignment(self):
        self.data["samples"][2][0] = 108
        self.assertEqual(timing.stats(timing.align(self.data, self.events, "a"))["early_ms"], 2)
        self.data["samples"][2][3] += 1
        with self.assertRaises(ValueError):
            timing.align(self.data, self.events, "a")
        with self.assertRaises(ValueError):
            timing.align(self.data, self.events[:1], "a")

    def test_serialized_plan_and_inconsistent_metadata(self):
        start = [1500]*6
        end = [1500, 1600, 1500, 1500, 1500, 1500]
        points = [[0, start], [500, end]]
        _, events, info = timing.sm.plan(points, timing.sm.params_for())
        rows = [[t+1, "target", *frame] for t, frames in events for frame in frames]
        rows.extend([info["duration_ms"]+500+j, "endpoint", j%6, end[j%6], None] for j in range(18))
        wrapper = dict(trace=dict(columns=COLUMNS, samples=rows), tier="standard", smooth_info=info)
        with tempfile.TemporaryDirectory() as d:
            index = Path(d)/"index.json"
            index.write_text(json.dumps([dict(file="a.json", group="baseline")]))
            path = Path(d)/"a.json"
            path.write_text(json.dumps(wrapper))
            result = timing.analyze(index, points, None, 0)
            self.assertEqual(result["axes"]["001"]["late_ms"], 1)
            self.assertEqual(result["overall"]["below_duration"], 0)
            info["params"]["guard_ms"] += 1
            path.write_text(json.dumps(wrapper))
            with self.assertRaisesRegex(ValueError, "参数不符"):
                timing.analyze(index, points, None, 0)
