"""只测报告合同与规划一致性，不固定运行机器速度。"""
from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from test_axis_bias import synthetic
from test_smooth_bias import track
from tools import bench_plan as bench


class Bench(unittest.TestCase):
    def test_synthetic(self):
        points = bench.synthetic(5)
        snapshot = json.dumps(points)
        data = bench.benchmark(points, 2)
        self.assertEqual([r["tier"] for r in data["results"]], list(bench.sm.TIERS))
        for row in data["results"]:
            self.assertTrue(row["ok"])
            self.assertEqual(len(row["elapsed_ms"]), 2)
            self.assertEqual(row["sha256"], bench.digest(bench.sm.plan(points, tier=row["tier"])))
            self.assertIsNone(row["peak_bytes"])
        self.assertEqual(json.dumps(points), snapshot)

    def test_cli_and_table(self):
        with TemporaryDirectory() as d, redirect_stdout(StringIO()) as stream, redirect_stderr(StringIO()):
            root = Path(d)
            rec, table = root/"recording.json", root/"table.json"
            raw = json.dumps(track(2, 2150, 2050))
            rec.write_text(raw)
            table.write_text(json.dumps(synthetic()))
            args = ["--recording", str(rec), "--repeat", "1", "--table", str(table),
                    "--json", "--out", str(root/"out")]
            code = bench.main(args)
            report = json.loads(stream.getvalue())
            self.assertEqual(len(report["results"]), 6)
            self.assertEqual(code, int(any(not r["ok"] for r in report["results"])))
            self.assertEqual(report["results"][1]["bias_compensation"]["gated"], {"002": 1})
            self.assertEqual(report, json.loads((root/"out/summary.json").read_bytes()))
            self.assertIn("standard", (root/"out/report.md").read_text("utf8"))
            self.assertEqual(rec.read_text(), raw)
            self.assertEqual(bench.main(["--synthetic", "3", "--repeat", "1", "--memory"]), 0)
            for bad in (["--repeat", "0"], ["--synthetic", "1"], ["--table", str(root/"missing")],
                        ["--out", str(root/"out")], ["--out", root.anchor+"forbidden-r13"]):
                self.assertEqual(bench.main(["--synthetic", "3", "--repeat", "1"]+bad), 1)
