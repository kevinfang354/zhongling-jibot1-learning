"""synthetic 静态偏置模型与 1f0ab84 离线计划快照。"""
from dataclasses import replace
import hashlib
import json
from pathlib import Path
from statistics import median
from tempfile import TemporaryDirectory
import unittest

import smooth_motion as sm
from test_axis_bias import synthetic


def track(axis, a, b):
    start, end = [1500]*6, [1500]*6
    start[axis], end[axis] = a, b
    return [[0, start], [500, end]]


def frames(events, axis):
    return [(due, p, ms) for due, group in events for j, p, ms in group if j == axis]


class Feedforward(unittest.TestCase):
    def test_off_by_default_baseline(self):
        raw = json.loads((Path(sm.__file__).parent/"teach_recording.json").read_bytes())["points"]
        hashes = {"standard": "f27c9409d03073fadee1ba00d2f0f51992de51b4f3679bbf0c0c9f490e5abcd8",
                  "degraded": "b382b646b778b2f5692a8d8af64156b2a5c96fc93fe92dc7f4baa0498c403d62",
                  "fragile": "b2ca48ece1b276d24054fdf0575f4524e1d854ffc0f1a579a15e5873d057ebdd"}
        for tier, expected in hashes.items():
            self.assertIsNone(sm.params_for(tier).bias_table)
            result = sm.plan(raw, tier=tier)
            sm.check_events(result[0][0][1], result[1], sm.params_for(tier))
            self.assertEqual(hashlib.sha256(json.dumps(result, separators=(",", ":")).encode()).hexdigest(),
                             expected)

    def test_params(self):
        with TemporaryDirectory() as folder:
            path = Path(folder)/"smooth_params.json"
            path.with_name("table.json").write_text(json.dumps(synthetic()))
            for value in (synthetic(), "table.json"):
                path.write_text(json.dumps(dict(bias_table=value)))
                self.assertEqual(sm.load_params(path).bias_table, synthetic())
                self.assertEqual(sm.load_params(path).bias_gate_p, 12.0)
                self.assertEqual(sm.params_dict(sm.load_params(path))["bias_table"], synthetic())
                self.assertEqual(sm.params_dict(sm.load_params(path))["bias_gate_p"], 12.0)
                self.assertTrue(sm.plan(track(2, 2150, 2050), params_path=path)[2]["bias_compensation"]["enabled"])
            path.write_text(json.dumps(dict(bias_table=synthetic(), bias_gate_p=7)))
            self.assertEqual(sm.load_params(path).bias_gate_p, 7.0)
            self.assertNotIn("bias_gate_p", sm.params_dict(sm.params_for()))
            bad = synthetic()
            bad["axes"]["001"]["bias_pos"][1] = float("nan")
            for value in (None, {}, bad, "missing.json", [], True, {"schema": 1, "axes": {"001": {}}}):
                path.write_text(json.dumps(dict(bias_table=value)))
                with self.assertRaisesRegex(ValueError, "偏置|bias_pos"):
                    sm.load_params(path)
            for value in (None, -1, float("nan"), float("inf"), "3", True):
                path.write_text(json.dumps(dict(bias_table=synthetic(), bias_gate_p=value)))
                with self.assertRaisesRegex(ValueError, "bias_gate_p"):
                    sm.load_params(path)

    def test_bias_gate_run_end(self):
        table = synthetic()
        table["axes"]["001"]["bias_pos"] = [3, 3, 3]
        params = replace(sm.params_for(), bias_table=table)
        nominal = frames(sm.plan(track(1, 1950, 2000))[1], 1)
        self.assertEqual([p for _, p, _ in nominal], [1957, 1997, 2000])
        points, events, info = sm.plan(track(1, 1950, 2000), params)
        self.assertEqual(frames(events, 1), [(0, 1954, 283), (283, 1994, 360), (643, 2000, 229)])
        self.assertEqual(info["bias_compensation"]["gated"], {"001": 1})
        self.assertEqual(points, sm.plan(track(1, 1950, 2000))[0])
        sm.check_events(points[0][1], events, params)
        # 下行末块反解会越过末目标时停止在上一块指令，允许末块零速保持。
        points, events, info = sm.plan(track(2, 2150, 2050), params)
        self.assertEqual(frames(events, 2),
                         [(0, 2124, 314), (314, 2105, 149), (463, 2042, 372),
                          (835, 2033, 146), (981, 2033, 211)])
        self.assertEqual(info["bias_compensation"]["gated"], {"002": 1})
        sm.check_events(points[0][1], events, params)

    def test_synthetic_error_and_fix(self):
        before, after = [], []
        params = replace(sm.params_for(), bias_table=synthetic(), bias_gate_p=0.0)
        for axis, bias in [(1, 15), (2, 19)]:
            for length in (90, 100, 110, 120, 130):
                raw = track(axis, 2150, 2150-length)
                original, plain, _ = sm.plan(raw)
                points, changed, info = sm.plan(raw, params)
                self.assertEqual(points, original)
                self.assertEqual(info["bias_compensation"]["axes"][f"{axis:03}"], "已覆盖")
                self.assertEqual(frames(changed, axis), [(t, p-bias, d) for t, p, d in frames(plain, axis)])
                self.assertTrue(all(500 <= p <= 2500 for _, p, _ in frames(changed, axis)))
                desired = points[-1][1]
                before.append(abs(frames(plain, axis)[-1][1]+bias-desired[axis]))
                measured = desired.copy()
                measured[axis] = frames(changed, axis)[-1][1]+bias
                after.append(abs(measured[axis]-desired[axis]))
                measured[axis] += 20
                self.assertEqual(sm.endpoint_fix(measured, desired, info["params"]),
                                 [(axis, desired[axis]-(40 if axis == 1 else 20), 240)])
        self.assertEqual((median(before), median(after)), (17, 0))
        raw = track(1, 1900, 2000)
        self.assertEqual(frames(sm.plan(raw, params)[1], 1)[-1][1], 1997)

    def test_whole_axis_coverage(self):
        params = replace(sm.params_for(), bias_table=synthetic())
        for raw, reason in [(track(2, 2190, 2090), "轨迹超出覆盖"),
                            (track(2, 2080, 1980), "无覆盖内整数解"),
                            (track(4, 1500, 1400), "无表")]:
            _, events, info = sm.plan(raw, params)
            self.assertEqual(events, sm.plan(raw)[1])
            self.assertIn(reason, info["bias_compensation"]["axes"].values())
        raw = track(2, 2150, 2050)
        raw.insert(1, [250, [1500, 1500, 2180, 1500, 1500, 1500]])
        self.assertEqual(sm.plan(raw, params)[1], sm.plan(raw)[1])

    def test_base_schedule_and_gripper(self):
        table = synthetic()
        table["axes"]["005"] = table["axes"]["001"]
        raw = track(0, 1500, 1400)
        for i, row in enumerate(raw):
            row[1][1] = row[1][5] = 2100-i*100
        params = replace(sm.params_for(), bias_table=table)
        _, original, _ = sm.plan(raw)
        points, changed, info = sm.plan(raw, params)
        sm.check_events(points[0][1], changed, params)
        self.assertNotEqual(frames(original, 1), frames(changed, 1))
        for axis in (0, 5):
            self.assertEqual(frames(original, axis), frames(changed, axis))
        self.assertEqual(frames(changed, 1)[0][0]-frames(changed, 0)[0][0], 30)
        self.assertTrue(all(ms >= 300 for _, _, ms in frames(changed, 0)))
        self.assertEqual(info["bias_compensation"]["axes"]["005"], "夹爪保护")

    def test_reverse_and_base_compensation(self):
        table = synthetic()
        table["axes"]["000"] = table["axes"]["001"]
        params = replace(sm.params_for(), bias_table=table, bias_gate_p=0.0)
        raw = track(0, 2100, 2030)
        points, changed, _ = sm.plan(raw, params)
        self.assertEqual(frames(changed, 0), [(t, p-15, d) for t, p, d in frames(sm.plan(raw)[1], 0)])
        sm.check_events(points[0][1], changed, params)
        raw = [[i*500, [1500, p, 1500, 1500, 1500, 1500]]
               for i, p in enumerate([2100, 2000, 2000, 2100])]
        previous = 2100
        expected = []
        for due, p, ms in frames(sm.plan(raw)[1], 1):
            expected.append((due, p-(15 if p < previous else 3), ms))
            previous = p
        self.assertEqual(frames(sm.plan(raw, params)[1], 1), expected)

    def test_unsafe_compensation_rejected(self):
        for bias in (90, -15, -7):
            table = synthetic()
            table["axes"]["001"]["bias_neg"] = [bias]*3
            with self.assertRaisesRegex(ValueError, "反向|加速度"):
                sm.plan(track(1, 2150, 2050),
                        replace(sm.params_for(), bias_table=table, bias_gate_p=0.0))
        with self.assertRaisesRegex(ValueError, "弦偏差"):
            sm.plan(track(2, 2150, 2070),
                    replace(sm.params_for(), bias_table=synthetic(), bias_gate_p=0.0))
