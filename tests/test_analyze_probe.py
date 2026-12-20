"""临时目录内的 synthetic E1 批次。"""
from contextlib import redirect_stdout
import csv
import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from xml.etree import ElementTree

import axis_bias
from experiments.analysis import e1
from experiments.recorder import Recorder, digest, dump
from tools import analyze_probe as probe


def synthetic(base):
    grid = list(range(1975, 2176, 25))
    for i in range(36):
        d, sweep = (1, -1)[i//9 % 2], i//18+1
        target = grid[::d][i%9]
        tags = dict(batch="synthetic", condition="synthetic", synthetic=True, sweep=sweep,
                    direction=d, start_p=target-25*d)
        meta = dict(experiment="E1", tags=tags, commit="a"*40, dirty=False, ipv="@IPV2!",
                    settings={"synthetic": True}, recording_sha256=digest(grid),
                    started_at=f"2026-01-01T00:00:{i:02d}+00:00")
        with Recorder(base/"runs/E1", f"synthetic_{i:02}", meta) as run:
            dump(run.path/"recording.json", grid)
            run.event("target", 2, target, 400, t_ms=0)
            for t in (800, 900, 1000):
                run.event("read", 2, target+(19 if d < 0 else 0)+2*(sweep-1), t_ms=t)
            run.finish(dict(status="ok", estop=False, safety_ok=True, hold_ok=True,
                            limits_ok=True, no_extrapolation=True))


class Analyze(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        temp = TemporaryDirectory()
        cls.addClassCleanup(temp.cleanup)
        cls.base = Path(temp.name)
        synthetic(cls.base)
        assert e1.run(cls.base)[0]
        cls.path = cls.base/"tables/E1_probe.csv"

    def test_runs(self):
        out = self.base/"analysis"
        stream = io.StringIO()
        with redirect_stdout(stream):
            code = probe.main(["--runs", str(self.base/"runs/E1"), "--out", str(out), "--json"])
        self.assertEqual(code, 0)
        result = json.loads(stream.getvalue())
        self.assertTrue(result["synthetic"])
        self.assertEqual(result["runs"], 36)
        self.assertEqual(result["fits"]["002"]["bias_neg"], dict(a=0, b=20, max_abs_p=0, rms_p=0))
        with (out/"summary.csv").open(encoding="utf8") as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(len(rows), 18)
        self.assertEqual(float(rows[0]["repeat_p"]), 2)
        self.assertEqual(float(rows[0]["backlash_p"]), -19)
        self.assertIn("RMS", (out/"report.md").read_text("utf8"))
        for kind, n in [("bias", 2), ("backlash", 1)]:
            svg = ElementTree.parse(out/f"002_{kind}.svg")
            self.assertEqual(len(svg.findall(".//{*}polyline")), n)
        table = axis_bias.load(out/"bias_table.json")
        self.assertEqual(axis_bias.command(table, 2, 2050, -1), 2030)
        self.assertIsNone(axis_bias.command(table, 2, 1975, -1))

    def test_csv_and_output_limits(self):
        out = self.base/"csv"
        result = probe.analyze(out, csv_path=self.path)
        self.assertEqual(result["ranges"], {"002": [1975, 2175]})
        self.assertIsNone(result["synthetic"])
        for dest in (out, self.base/"runs/E1/sub", Path(self.base.anchor)/"forbidden-r11"):
            with self.assertRaises(ValueError):
                probe.analyze(dest, runs=self.base/"runs/E1")

    def test_incomplete_and_inconsistent(self):
        rows = probe.from_csv(self.path)
        for bad in (rows[1:], [r for r in rows if r["direction"] == 1],
                    [dict(rows[0], measured_p=2001)]+rows[1:],
                    [dict(rows[0], measured_p=1984)]+rows[1:],
                    [dict(rows[0], batch="other")]+rows[1:]):
            with self.assertRaises(ValueError):
                probe.summarize(bad)
        with self.path.open(encoding="utf8") as f:
            raw = list(csv.DictReader(f))
        for key, value in [("status", "失败"), ("bias_p", "100"), ("span_p", "4")]:
            path = self.base/"bad.csv"
            with path.open("w", encoding="utf8", newline="") as f:
                writer = csv.DictWriter(f, list(raw[0]))
                writer.writeheader()
                writer.writerows([{**raw[0], key: value}]+raw[1:])
            with self.assertRaises(ValueError):
                probe.analyze(self.base/"invalid", csv_path=path)
            self.assertFalse((self.base/"invalid").exists())
