"""合成输入，分别约束名义轨迹、前馈指令与终点回读。"""
from dataclasses import replace
import hashlib
import json
import math
import unittest

import axis_bias
import smooth_motion as sm
from test_axis_bias import synthetic
from test_bias_gating_properties import compensate
from test_smooth_bias import frames, track


class MotionBoundaries(unittest.TestCase):
    def test_empty_repeated_and_bad_time(self):
        a, b = track(1, 1950, 2000)
        for bad in ([], [a], [a, a], [a, [500, a[1]]], [[-.1, a[1]], b],
                    [[[0], a[1]], [[500], b[1]]], [a, []], [a, [10**400, b[1]]]):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                sm.plan(bad)
        cfg = replace(sm.params_for(), bias_table=synthetic())
        points = [a, [200, a[1]], b, [700, b[1]]]
        plan = sm.plan(points, cfg)
        self.assertEqual(plan, sm.plan(points, cfg))
        self.assertEqual(plan[2]["bias_compensation"]["axes"]["002"], "静止")
        self.assertEqual(frames(plan[1], 2), [])

    def test_integer_edges_and_ties(self):
        curve = dict(range=[1000, 1010], targets=[1000, 1001, 1002, 1010],
                     bias_pos=[0, 1, 4, 4], bias_neg=[-4]*4)
        table = dict(schema=1, axes={"001": curve})
        # y = 1000, 1002, 1006, 1014。误差 1 可取较低指令，2 不可取。
        for p, q in ((999, None), (1000, 1000), (1001, 1000), (1003, 1001),
                     (1004, None), (1010, 1006), (1011, None)):
            self.assertEqual(axis_bias.command(table, 1, p, 1), q)
        for p, q in ((999, None), (1000, 1004), (1006, 1010), (1007, None)):
            self.assertEqual(axis_bias.command(table, 1, p, -1), q)

    def test_one_pulse_turn_and_exact_gate(self):
        for gate in (0, math.nextafter(1., 0.)):
            self.assertEqual(compensate([1980, 1979, 1990], gate)[0], [1977, 1976, 1987])
        sent, info = compensate([1980, 1979, 1990], 1)
        self.assertEqual(sent, [1977, 1977, 1987])
        self.assertEqual(info["gated"], {"001": 1})
        with self.assertRaisesRegex(ValueError, "停段"):
            compensate([2003, 2004], 12)  # 非末块恰好反解至起点
        self.assertEqual(compensate([1980, 1977], 3)[0], [1977, 1977])

    def test_endpoint_uses_nominal_even_after_clamp(self):
        points = track(2, 2150, 2050)
        path, events, info = sm.plan(points, replace(sm.params_for(), bias_table=synthetic()))
        target = path[-1][1]
        measured = target.copy()
        measured[2] = frames(events, 2)[-1][1]
        measured[5] -= 40
        self.assertEqual((target[2], measured[2]), (2050, 2033))
        self.assertEqual(sm.endpoint_fix(measured, target, info["params"]), [(2, 2067, 204)])
        self.assertIsNone(sm.endpoint_fix(measured, target, info["params"], round_index=2))
        measured[2] = 2004
        self.assertIsNone(sm.endpoint_fix(measured, target, info["params"]))

    def test_base_frame_and_moving_gripper(self):
        points = track(0, 1500, 1412)
        points[1][1][5] = 1540
        table = synthetic()
        table["axes"]["005"] = dict(range=[1400, 1600], targets=[1400, 1600],
                                    bias_pos=[4]*2, bias_neg=[4]*2)
        _, sent, info = sm.plan(points, replace(sm.params_for(), bias_table=table))
        self.assertEqual(info["bias_compensation"]["axes"]["005"], "夹爪保护")
        self.assertTrue(frames(sent, 5))
        self.assertEqual(frames(sent, 5), frames(sm.plan(points)[1], 5))
        self.assertTrue(frames(sent, 0))
        for _, group in sent:
            for axis, _, ms in group:
                if axis == 0:
                    self.assertEqual(len(group), 1)
                    self.assertGreaterEqual(ms, 300)
        for group in ([(0, 1450, 299)], [(0, 1450, 300), (5, 1540, 300)]):
            with self.assertRaises(ValueError):
                sm.check_events(points[0][1], [(0, group)])

    def test_disabled_params_bytes(self):
        expected = {
            "standard": "33a39ae715da59e9470f0ff6a1cae7c4086102e7f9ea0cbdb89ca7318e118d8f",
            "degraded": "bb318205da64abb130c9df73c8b8f3448dec07585f58bf30d5197d375273b005",
            "fragile": "9d86d18477f4258094ec27409a294aabb4d7016041daf5bc911e2565736b924b",
        }
        for tier, digest in expected.items():
            for gate in (0, 12, 30):
                cfg = replace(sm.params_for(tier), bias_gate_p=gate)
                raw = json.dumps(sm.params_dict(cfg), separators=(",", ":")).encode()
                self.assertEqual(hashlib.sha256(raw).hexdigest(), digest)
