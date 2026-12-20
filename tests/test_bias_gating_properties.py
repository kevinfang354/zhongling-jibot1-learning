"""合成门控块的独立整数与运动学核算。"""
from dataclasses import replace
import itertools
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import axis_bias
import smooth_motion as sm
from test_axis_bias import synthetic
from test_smooth_bias import frames, track


def compensate(targets, gate, *, bias=3, times=None, duration=500, chord=0):
    table = synthetic()
    curve = table["axes"]["001"]
    curve["bias_pos"] = curve["bias_neg"] = [bias]*3
    params = replace(sm.params_for(), bias_table=table, bias_gate_p=gate)
    start = [1500, 2000, 1500, 1500, 1500, 1500]
    audit = dict(low=[1950]*6, high=[2050]*6, chord=[chord]*6)
    events = [(times[i] if times else i*duration, ((1, p, duration),)) for i, p in enumerate(targets)]
    sm.check_events(start, events)
    changed, info = sm._bias_events(start, events, params, audit)
    sm.check_events(start, changed)
    return [p for _, p, _ in frames(changed, 1)], info


class Gating(unittest.TestCase):
    def test_turn_and_clamp(self):
        targets = [1980, 1978, 1984, 2000, 2002, 1980]
        out, info = compensate(targets, 2)
        self.assertEqual(out, [1977, 1977, 1981, 1997, 2002, 1977])
        self.assertEqual(info["gated"], {"001": 2})

    def test_thresholds_exhaustive(self):
        accepted = 0
        for steps in itertools.product((-10, -2, 2, 10), repeat=3):
            targets = list(itertools.accumulate(steps, initial=2000))[1:]
            for gate in (0, 1, 2, 100):
                expected, count = [], 0
                last = 2000
                for i, (p, delta) in enumerate(zip(targets, steps)):
                    end = i == 2 or steps[i+1]*delta < 0
                    if end and abs(delta) <= gate:
                        q = max(last, p) if delta > 0 else min(last, p)
                        count += 1
                    else:
                        q = p-1
                    expected.append(q)
                    last = q
                actual, info = compensate(targets, gate, bias=1)
                self.assertEqual(actual, expected)
                self.assertEqual(info["gated"], {"001": count})
                self.assertEqual(set(info), {"enabled", "axes", "gated"})
                for q, prev, step in zip(actual, [2000]+actual, steps):
                    self.assertGreater((q-prev)*step, 0)
                    self.assertLessEqual(abs(q-prev)/.5, sm.RATE[1])
                accepted += 1
        self.assertEqual(accepted, 256)

    def test_stop_reverse_chord_limits(self):
        for step in (2, 3):
            with self.assertRaisesRegex(ValueError, "反向"):
                compensate([2000+step], 0)
        self.assertEqual(compensate([2003], 3, chord=3)[0], [2003])
        with self.assertRaisesRegex(ValueError, "弦偏差"):
            compensate([2003], 3, chord=3.01)
        # 200 ms 块加速到 60 P/s，再到 80 P/s，末块停车需 800 P/s²。
        with self.assertRaisesRegex(ValueError, "终点加速度"):
            compensate([2012, 2028], 20, duration=200, bias=0)
        with self.assertRaisesRegex(ValueError, "停车加速度"):
            compensate([2012, 2028, 2030], 20, duration=200, times=[0, 200, 401], bias=0)
        with self.assertRaisesRegex(ValueError, "速度"):
            compensate([2040], 100, duration=100)

    def test_multistroke_zero_gate(self):
        points = [[500*i, [1500, p, 1500, 1500, 1500, 1500]]
                  for i, p in enumerate([2100, 2000, 2000, 2100, 2100, 2000])]
        table = synthetic()
        params = replace(sm.params_for(), bias_table=table, bias_gate_p=0)
        nominal, plain, _ = sm.plan(points)
        result = sm.plan(points, params)
        self.assertEqual(result, sm.plan(points, params))
        self.assertEqual(result[0], nominal)
        self.assertEqual(result[2]["bias_compensation"]["gated"], {"001": 0})
        last = 2100
        expected = []
        for t, p, ms in frames(plain, 1):
            expected.append((t, axis_bias.command(table, 1, p, 1 if p > last else -1), ms))
            last = p
        self.assertEqual(frames(result[1], 1), expected)

    def test_guard_and_base_minimum_even_without_curve(self):
        raw = track(0, 1500, 1515)
        raw[-1][1][1] += 8
        for table in (None, synthetic()):
            with self.assertRaisesRegex(ValueError, "300"):
                sm.plan(raw, replace(sm.params_for(), guard_ms=100, bias_table=table))
        sm.check_events([1500]*6, [(0, [(0, 1501, 300)])])

    def test_invalid_gate_without_table(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp)/"params.json"
            for bad in (None, True, [], "2", -1, math.nan, math.inf, -math.inf):
                path.write_text(json.dumps({"bias_gate_p": bad}))
                with self.assertRaisesRegex(ValueError, "bias_gate_p"):
                    sm.load_params(path)
                with self.assertRaises(ValueError):
                    replace(sm.params_for(), bias_gate_p=bad)
