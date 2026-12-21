from dataclasses import replace
import random
import unittest
from unittest.mock import patch

import smooth_motion as sm
from tools import fuzz_planner as fuzz


class Fuzz(unittest.TestCase):
    def test_deterministic(self):
        first = fuzz.run(20261221, 10)
        self.assertEqual(first, fuzz.run(20261221, 10))
        self.assertGreater(first["counts"]["passed"], 0)
        self.assertGreater(first["counts"]["rejected"], 0)
        self.assertNotIn("exception", first["counts"])
        self.assertEqual(set(first["examples"]), {"实际块弦偏差超过 3 P"})
        self.assertEqual(len(first["chord_warnings"]), first["counts"]["audit_failed"])
        hit = first["chord_warnings"][0]
        self.assertEqual(hit["index"], 2)
        self.assertEqual(hit["axes"]["000"]["status"], "轨迹超出覆盖")
        self.assertGreater(hit["axes"]["000"]["chord_p"], 3)

    def test_base_merged_chord(self):
        rng = random.Random(20261221)
        for _ in range(3):
            case = fuzz.generate(rng)
        failure = fuzz.outcome(case)
        minimal = fuzz.minimize(case, failure)
        self.assertEqual(fuzz.outcome(minimal), failure)
        self.assertEqual(len(minimal["points"]), 2)
        self.assertEqual(failure, ("audit_failed", "实际块弦偏差超过 3 P"))
        minimal["table"]["axes"] = {"000": dict(range=[1300, 1600], targets=[1300, 1600],
                                               bias_pos=[0, 0], bias_neg=[0, 0])}
        self.assertEqual(fuzz.outcome(minimal), ("rejected", "000 前馈实际块弦偏差超过 3 P"))

    def test_chord_before_and_after_merge(self):
        from tools.reproduce_base_chord import reproduce
        result = reproduce()
        self.assertEqual([b["end_ms"] for b in result["grid"]], [366, 652, 958, 1335])
        self.assertTrue(all(b["chord_p"] < 3 for b in result["grid"][:3]))
        self.assertGreater(result["grid"][-1]["chord_p"], 3)  # 吸收短尾
        first, merged, tail = result["blocks"]
        self.assertEqual((merged["start_ms"], merged["end_ms"]), (366, 958))
        self.assertAlmostEqual(merged["chord_p"], 3.3041, places=4)
        self.assertGreater(first["command_error_p"], 3)
        self.assertEqual(tail["chord_p"], result["grid"][-1]["chord_p"])
        self.assertTrue(all(c["unchanged"] and c["status"] == "无表" for c in result["controls"]))
        self.assertEqual(result["covered_rejection"], "000 前馈实际块弦偏差超过 3 P")

    def test_fragile_deadband_accumulation(self):
        # seed 20261221，索引 8490。003 跳过 768，下一块 782→761 只有 166 ms。
        points = [[0, [1500, 1960, 2050, 820, 1500, 1350]],
                  [250, [1500, 1912, 2050, 757, 1438, 1304]],
                  [500, [1500, 2007, 2050, 725, 1436, 1295]]]
        table = dict(schema=1, axes={"005": dict(range=[1190, 1510], targets=[1190, 1510],
                                                bias_pos=[-1, 1], bias_neg=[3, 4])})
        for bias in (None, table):
            cfg = replace(sm.params_for("fragile"), bias_table=bias)
            with self.assertRaisesRegex(ValueError, "003.*速率"):
                sm.plan(points, cfg)
        for tier in ("standard", "degraded"):
            self.assertTrue(sm.plan(points, tier=tier)[1])

    def test_unexpected_error(self):
        with patch.object(fuzz, "inspect", side_effect=ValueError("复查失败")):
            self.assertEqual(fuzz.outcome({})[0], "exception")
