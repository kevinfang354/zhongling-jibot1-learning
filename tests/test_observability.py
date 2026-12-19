import csv
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from experiments.analysis import observability as obs


class Sampling(unittest.TestCase):
    def test_stats(self):
        result = obs.stats([10, 20, 30, 40, 50], 30)
        self.assertEqual(result["p50_ms"], 30)
        self.assertEqual(result["p90_ms"], 46)
        self.assertEqual(result["fraction_gt"], .4)

    def test_random_phase(self):
        a = obs.arrivals([10, 90])
        np.testing.assert_array_equal(a, obs.arrivals([10, 90]))
        self.assertAlmostEqual(np.mean(a[:, 0] <= 10), .2, delta=.02)
        for row in obs.coverage([10, 90]):
            p = [row[f"prob_{t}ms"] for t in obs.LENGTHS]
            self.assertEqual(p, sorted(p))
            self.assertLessEqual(row["L80_ms"], row["L95_ms"])
        self.assertAlmostEqual(np.mean(obs.arrivals([20])[:, 2] <= 50), .5, delta=.02)

    def test_archives(self):
        def hashes():
            return {p: sha256(p.read_bytes()).digest() for p in (obs.BASE/"E0").glob("*/trace.jsonl")}
        before = hashes()
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            obs.run(root, fps=[25])
            with (root/"experiments/tables/C3_observability.csv").open(encoding="utf8") as f:
                rows = list(csv.DictReader(f))
            for name in [*(p.parent.name for p in before), "汇总"]:
                group = [r for r in rows if r["run_id"] == name]
                self.assertEqual({r["axis"] for r in group}, {obs.MOVING, *(f"{j:03d}" for j in range(6))})
                self.assertTrue(all(int(r["n"]) > 0 for r in group))
            self.assertTrue(any(r["axis"] == "25fps" for r in rows))
        self.assertEqual(before, hashes())
