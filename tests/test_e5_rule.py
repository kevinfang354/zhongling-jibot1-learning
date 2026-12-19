"""synthetic 侧视序列，仅在临时目录生成。"""
import csv
from hashlib import sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from experiments.analysis.e5 import stalls
from tools.derive_e5_rule import derive


class Candidate(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.file = Path(tmp.name)/"synthetic.json"
        self.data = dict(synthetic=True, fps=25, samples=[[i*40, i%2*.5] for i in range(12)],
                         mm_per_px=.1, known_displacement_mm=5, windows_ms=[[0, 400]], frozen=True)

    def rule(self, **kw):
        self.file.write_text(json.dumps(dict(self.data, **kw)), encoding="utf8")
        return derive(self.file)

    def test_deterministic(self):
        r = self.rule()
        self.assertEqual(r, derive(self.file))
        self.assertFalse(r["frozen"])
        self.assertEqual(r["basis"]["source_sha256"], sha256(self.file.read_bytes()).hexdigest())
        self.assertEqual([r[k] for k in ("span_px", "min_pause_ms", "max_gap_ms")], [1, 120, 60])
        self.assertEqual(r["basis"]["rank"], 9)
        self.assertEqual(r["basis"]["quantile_px"], .5)

    def test_monotonic(self):
        a = self.rule()
        b = self.rule(samples=[[t, 5*x] for t, x in self.data["samples"]])
        c = self.rule(fps=50, samples=[[t/2, x] for t, x in self.data["samples"]])
        self.assertGreater(b["span_px"], a["span_px"])
        for k in ("min_pause_ms", "max_gap_ms"):
            self.assertLess(c[k], a[k])

    def test_windows(self):
        rule = self.rule()

        def evaluate(samples):
            return stalls([dict(start_ms=0, end_ms=400, samples=samples)], rule)
        frames = [[t, t] for t in range(0, 401, 40)]
        self.assertEqual(evaluate(frames), 0)
        self.assertEqual(evaluate([[t, min(t, 200)] for t, _ in frames]), 200)
        for bad in (frames[1:], frames[:-1], frames[:2]+frames[3:], frames+[[440, 0]]):
            self.assertRaises(ValueError, evaluate, bad)
        self.assertRaises(ValueError, self.rule, samples=self.data["samples"][:2]+self.data["samples"][3:])
        self.assertRaises(ValueError, self.rule, windows_ms=[[-1, 400]])
        self.assertRaises(ValueError, self.rule, windows_ms=[[0, 200], [160, 400]])

    def test_csv(self):
        path = self.file.with_suffix(".csv")
        with path.open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["fps", "t_ms", "x_px", "windows_ms", "synthetic"])
            for t, x in self.data["samples"]:
                w.writerow([25, t, x, "[[0,400]]", "true"])
        self.assertEqual(derive(path)["span_px"], self.rule()["span_px"])
        self.assertFalse(derive(path)["frozen"])
