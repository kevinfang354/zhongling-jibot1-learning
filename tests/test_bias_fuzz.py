"""固定种子，全部合成。采集入口在任何外部操作前拦截。"""
from contextlib import redirect_stdout
from dataclasses import replace
from io import StringIO
import json
import math
from pathlib import Path
import random
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np

import axis_bias
from experiments.analysis import common
import smooth_motion as sm
from test_axis_bias import synthetic
from test_smooth_bias import frames
from tools import analyze_probe, collect_probe


class BiasFuzz(unittest.TestCase):
    def test_inverse_and_invalid_tables(self):
        rng = random.Random(1305)
        for i in range(80):
            table = synthetic()
            curve = table["axes"]["001"]
            for field, sign in (("bias_neg", -1), ("bias_pos", 1)):
                bias = curve[field] = [rng.randint(-30, 30) for _ in range(3)]
                for _ in range(5):
                    p = rng.randint(1800, 2200)
                    q = axis_bias.command(table, 1, p, sign)
                    if not max(1840, 1840+bias[0]) <= p <= min(2160, 2160+bias[2]):
                        self.assertIsNone(q)
                        continue
                    self.assertTrue(1840 <= q <= 2160)
                    j = int(q > 2000)
                    predicted = q+bias[j]+(bias[j+1]-bias[j])*(q-1840-160*j)/160
                    self.assertLessEqual(abs(predicted-p), 1)
            key, value = rng.choice([("range", [1840., 2160]), ("targets", [1840, 1840, 2160]),
                                     ("targets", [1840, 2200, 2160]), ("bias_neg", [0, -160, 0]),
                                     ("bias_pos", [0, 10**400, 0]), ("bias_pos", [0, math.nan, 0]),
                                     ("bias_neg", [0, math.inf, 0]), ("bias_neg", [0, True, 0])])
            curve[key] = value
            with self.assertRaises(ValueError):
                axis_bias.command(table, 1, 2000, 1)

    def test_random_strokes(self):
        rng = random.Random(20261221)
        accepted = rejected = 0
        for _ in range(32):
            table = synthetic()
            for field in ("bias_neg", "bias_pos"):
                table["axes"]["001"][field] = [rng.randint(-6, 6)]*3
            params = replace(sm.params_for(), bias_table=table, bias_gate_p=rng.choice([0, 2, 12, 60]))
            a, b = 2000+rng.randrange(40), 2000-rng.randrange(40, 90)
            points = [[i*500, [1500, p, 1500, 1500, 1500, 1500]]
                      for i, p in enumerate([a, b, b, a])]
            nominal = frames(sm.plan(points)[1], 1)
            try:
                plan = sm.plan(points, params)
            except ValueError as exc:
                self.assertRegex(str(exc), "前馈.*(速度|偏差)")
                rejected += 1
                continue
            accepted += 1
            self.assertEqual(plan, sm.plan(points, params))
            lane = frames(plan[1], 1)
            last = prev = a
            end = velocity = duration = 0
            for (due, q, ms), (t, p, d) in zip(lane, nominal, strict=True):
                self.assertEqual((due, ms), (t, d))
                self.assertGreaterEqual(due, end)
                self.assertTrue(1840 <= q <= 2160)
                self.assertGreaterEqual((q-last)*(p-prev), 0)
                dt = ms/1000
                v = (q-last)/dt
                if due > end:
                    self.assertLessEqual(2*abs(velocity), sm.ACCEL[1]*duration)
                    velocity = duration = 0
                self.assertLessEqual(abs(v), sm.RATE[1])
                self.assertLessEqual(2*abs(v-velocity), sm.ACCEL[1]*(duration+dt))
                last, prev, end, velocity, duration = q, p, due+ms, v, dt
            self.assertLessEqual(2*abs(velocity), sm.ACCEL[1]*duration)
        self.assertGreater(accepted, 0)
        self.assertGreater(rejected, 0)

    def test_bad_config(self):
        with TemporaryDirectory() as d:
            path = Path(d)/"params.json"
            path.write_text('{"bias_gate_p":1,"bias_gate_p":2}')
            with self.assertRaisesRegex(ValueError, "重复"):
                sm.load_params(path)
            for key, bad in [("tier", []), ("v", None), ("a", "123456"), ("j", [True]*6),
                             ("path_smooth_p", math.inf), ("guard_ms", .2), ("deadband", [0]*5+[{}]),
                             ("bias_gate_p", 10**400), ("dv_max", math.nan), ("fix_max_p", 10**400)]:
                path.write_text(json.dumps({key: bad}))
                with self.assertRaisesRegex(ValueError, key):
                    sm.load_params(path)

    def test_invalid_stats(self):
        for bad in ([], [True], [None], [1, math.inf], [math.nan], [10**400], [1e308, -1e308], "12"):
            with self.assertRaises(ValueError):
                common.paired_effect(bad)
        with self.assertRaises(ValueError):
            common.describe([1, math.nan])
        self.assertEqual(common.paired_effect(np.array([1, -2])), common.paired_effect([1, -2]))
        with self.assertRaises(ValueError):
            common.paired_stats([np.bool_(False)])
        self.assertIsNone(common.paired_stats([1])["sd"])
        self.assertEqual(common.paired_stats([0, 0])["p"], 1)

    def test_probe_guards(self):
        args = ["--axis", "0", "--grid", ",".join(map(str, range(1330, 1491, 20))),
                "--low", "1318", "--high", "1500", "--batch", "test", "--condition", "synthetic",
                "--duration-ms", "299", "--port", "synthetic"]
        with patch.object(collect_probe, "collect") as collect, redirect_stdout(StringIO()):
            self.assertEqual(collect_probe.main(args), 1)
            collect.assert_not_called()
        with TemporaryDirectory() as d:
            path = Path(d)/"probe.csv"
            out = Path(d)/"result"
            for content in ("status\n有效\n", "status,status\n有效,有效\n",
                            "run_id,batch,condition,commit,started,status,axis,direction,sweep,"
                            "target_p,start_p,measured_p,bias_p,span_p\n"
                            "r,b,c,v,2026-01-01,有效,1,1,1,2000,1960,2001,1,0\n"):
                path.write_text(content, encoding="utf8")
                with self.assertRaises(ValueError):
                    analyze_probe.analyze(out, csv_path=path)
                self.assertFalse(out.exists())
