from copy import deepcopy
import unittest
from unittest.mock import patch

from test_axis_bias import synthetic
from test_smooth_bias import track
from tools import sensitivity_bias_gate as gate
from tools.offline_report import ROOT


class Sensitivity(unittest.TestCase):
    def test_counts(self):
        points, table = track(2, 2150, 2050), synthetic()
        original = deepcopy((points, table))
        rows = gate.scan(points, table, (0, 12))
        self.assertEqual((points, table), original)
        self.assertEqual(len(rows), 6)
        self.assertEqual(rows[1]["gated_blocks"], 1)
        self.assertEqual(rows[1]["final"]["002"]["delta_p"], -17)
        self.assertEqual(rows[1]["covered"], ["002"])
        self.assertEqual(rows[1]["events"], rows[0]["events"])

    def test_failed_tier(self):
        with patch.object(gate, "audit", side_effect=ValueError("超限")):
            rows = gate.scan([], synthetic(), (0,))
        self.assertEqual([r["tier"] for r in rows], list(gate.sm.TIERS))
        self.assertTrue(all(not r["ok"] for r in rows))
        self.assertEqual(gate.render(dict(rows=rows, route="合成", table="合成")).count("超限"), 3)

    def test_invalid(self):
        for values in ([], [0, 0], [-1], [True], [float("nan")], [float("inf")]):
            with self.assertRaises(ValueError):
                gate.scan([], synthetic(), values)
        with self.assertRaises(ValueError):
            gate.save(ROOT/"tests/invalid", {}, "")
