from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from experiments.analysis import power
from experiments.analysis.common import paired_effect


class Power(unittest.TestCase):
    def test_rebuild_read_only(self):
        paths = [power.BASE/"tables"/f"{name}.csv" for name in ("endpoints", "holdout", "response")]
        before = [sha256(p.read_bytes()).digest() for p in paths]
        with TemporaryDirectory() as tmp:
            rows = power.run(Path(tmp))
            self.assertEqual(rows, power.run(Path(tmp)))
        self.assertEqual(before, [sha256(p.read_bytes()).digest() for p in paths])
        self.assertTrue(all(r["来源"] and r["性质"] == power.LABEL for r in rows))
        self.assertEqual({r["实验"] for r in rows}, {"E1", "E2", "E3", "E5 暂缓"})
        for source in {r["来源"] for r in rows if r["改善量"] != ""}:
            group = [r for r in rows if r["来源"] == source]
            probabilities = [r["概率"] for r in group]
            self.assertEqual(probabilities, sorted(probabilities))
            threshold = next(r["改善量"] for r in group if r["概率"] >= .8)
            self.assertEqual(threshold, group[0]["最小80效应"])
            self.assertIn(threshold-1, [r["改善量"] for r in group])

    def test_sample_sizes(self):
        rates = [np.mean(power.paired_limits(n) < 1) for n in (6, 10, 20)]
        self.assertTrue(rates[0] < rates[1] < rates[2])

    def test_agrees_with_direct_bootstrap(self):
        noise = np.random.default_rng(power.SEED).standard_normal((power.REPEATS, 10))
        limits = power.paired_limits(10)
        for row, limit in zip(noise[:5], limits):
            for shift in (-.001, .001):
                diff = sorted(row-limit-shift)
                report = paired_effect(diff)
                upper = float(report.split("CI [")[1].split("]")[0].split(", ")[1])
                p = float(report.split("p=")[1].split("（")[0])
                self.assertEqual(upper < 0 and p < .05, shift > 0)
