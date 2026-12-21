from dataclasses import replace
import unittest

import smooth_motion as sm
from test_axis_bias import synthetic
from test_smooth_bias import track
from tools.diagnose_bias_rejection import diagnose, violations


class Rejection(unittest.TestCase):
    def test_restart_after_gap_uses_zero(self):
        table = synthetic()
        table["axes"]["002"].update(bias_neg=[11]*3, bias_pos=[-4]*3)
        start = [1500, 1959, 2007, 1500, 1500, 1500]
        events = [(0, ((2, 1991, 500),)), (500, ((2, 1988, 380),)),
                  (900, ((2, 1991, 150),)), (1050, ((2, 2004, 597),))]
        for gate, speed in ((0, 120), (12, 100)):
            cfg = replace(sm.params_for("degraded"), bias_table=table, bias_gate_p=gate)
            bad, = violations(start, events, cfg, 2)
            self.assertEqual((bad["due_ms"], bad["gate"], bad["candidate_q"]), (900, False, 1995))
            self.assertEqual(bad["reasons"], ["加速度"])
            self.assertEqual((bad["previous_v"], bad["v"]), (0, speed))
            self.assertAlmostEqual(bad["amax"], 396)
            self.assertAlmostEqual(bad["a"], 2*speed/.15)
            audit = dict(low=[1988]*6, high=[2007]*6, chord=[0]*6)
            with self.assertRaisesRegex(ValueError, "002 前馈指令"):
                sm._bias_events(start, events, cfg, audit)

    def test_nonterminal_stop_and_controls(self):
        table = synthetic()
        table["axes"]["001"]["bias_pos"] = [5]*3
        rows = diagnose(track(1, 1959, 2155), table, (0, 12))
        self.assertEqual(len(rows), 18)
        for row in rows:
            if row["table"] == "002":
                self.assertTrue(row["ok"])
                self.assertEqual(row["compensation"]["axes"]["001"], "无表")
            elif row["tier"] == "fragile":
                self.assertFalse(row["ok"])
                first = row["violations"][0]
                self.assertEqual(first["reasons"], ["非门控停段"])
                self.assertEqual(first["previous_q"], first["candidate_q"])
                self.assertFalse(first["terminal"])
