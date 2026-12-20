"""合成平台轨迹，无设备、无历史文件。"""
from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from experiments.analysis import common
from tools import analyze_stream_trace as st
from tools.analyze_endpoint import COLUMNS

GOAL = [1500]*6


def check(t, err=0):
    return [[t+6*i+a, "endpoint", a, 1500+(err if a == 2 else 0)+i-1, None]
            for i in range(3) for a in range(6)]


def trace(err=0):
    return dict(columns=COLUMNS, samples=[[0, "target", 2, 1490, 200]]+check(210, err))


class Trace(unittest.TestCase):
    def test_final_and_rounds(self):
        data = trace(19)
        r = st.analyze(data, GOAL)
        self.assertTrue(r["completed"])
        self.assertFalse(r["within"])
        self.assertEqual(r["axes"]["002"]["span"], 2)
        data["samples"] += [[300, "target", 1, 1498, 200], [300, "target", 2, 1481, 200]]
        data["samples"] += check(501, 9)+[[600, "target", 2, 1491, 180]]+check(800, -1)
        r = st.analyze(dict(trace=data), GOAL)
        self.assertEqual((r["targets"], r["endpoint_reads"], r["fix_rounds"]), (4, 54, 2))
        self.assertEqual(r["axes"]["002"]["residual"], -1)
        self.assertEqual([v["ms"] for v in r["axes"]["002"]["fixes"]], [300, 600])
        self.assertEqual(r["axes"]["001"]["fixes"][0]["pulse"], 1498)
        self.assertTrue(r["within"])

    def test_incomplete_or_aborted(self):
        data = trace()
        for rows in ([], data["samples"][:1], data["samples"][:-1],
                     data["samples"]+[[300, "target", 2, 1500, 200]],
                     data["samples"][:-1]+[[300, "target", 2, 1500, 200]]+check(501)):
            self.assertFalse(st.analyze(dict(data, samples=rows), GOAL)["completed"])
        self.assertEqual(st.analyze(dict(trace=data, bad=True), GOAL)["status"], "中止")
        self.assertFalse(st.analyze(dict(data, truncated=True), GOAL)["completed"])
        with self.assertRaises(ValueError):
            st.analyze(dict(data, aborted=0), GOAL)
        data["samples"][-1][3] = None
        self.assertIsNone(st.analyze(data, GOAL)["axes"]["005"]["median"])

    def test_extra_checks_differ_from_truncation(self):
        data = trace()
        data["samples"][1][3] = 1375
        data["samples"] += [[t, "endpoint", 0, 1500, None] for t in (300, 400, 500)]
        row = st.analyze(dict(trace=data, group="baseline", pair=1), GOAL)
        self.assertTrue(row["completed"])
        self.assertFalse(row["three_reads"])
        self.assertEqual(row["axes"]["000"]["span"], 126)
        self.assertEqual(row["axes"]["000"]["median"], 1500)
        self.assertEqual(row["extra_checks"], ["第 1 轮 000"])
        other = st.analyze(dict(trace=trace(), group="feedforward", pair=1), GOAL)
        self.assertEqual(st.summarize([row, other])["pairs"], [])
        data["samples"].pop()
        self.assertFalse(st.analyze(data, GOAL)["completed"])

    def test_truncated_prefix(self):
        data = trace()
        data["samples"][:0] = [[0, "read", 1, 1500, None]]*(6000-len(data["samples"]))
        self.assertFalse(st.analyze(data, GOAL)["completed"])
        self.assertFalse(st.analyze(dict(trace=trace(), smooth_info={"commands": {"002": 2}}),
                                    GOAL)["completed"])
        self.assertFalse(st.analyze(trace(), GOAL, meta={"truncated": True})["completed"])

    def test_timing(self):
        data = trace()
        data["samples"].insert(1, [100, "target", 1, 1500, 100])
        self.assertTrue(st.analyze(data, GOAL)["timing_ok"])
        data["samples"][1][2] = 2
        self.assertEqual(st.analyze(data, GOAL)["overlaps"][0]["early_ms"], 100)

    def test_pairs(self):
        runs = [st.analyze(dict(trace=trace(e), group=st.GROUPS[g], pair=p), GOAL, name=str(i))
                for i, (g, p, e) in enumerate([(1, 2, 3), (0, 1, 8), (0, 2, -1), (1, 1, -2), (0, 3, 5)])]
        result = st.summarize(runs)
        self.assertEqual(result["unpaired"], ["4"])
        v = result["axes"]["002"]
        self.assertEqual(v["effect"], common.paired_effect([-6, 2]))
        self.assertEqual(v["absolute"], [4.5, 2.5])
        self.assertEqual(v["stats"]["p"], 1)
        with self.assertRaises(ValueError):
            st.summarize(runs+runs[:1])

    def test_cli(self):
        with TemporaryDirectory() as d, redirect_stdout(StringIO()), redirect_stderr(StringIO()):
            root = Path(d)
            src = root/"traces"
            src.mkdir()
            (src/"one.json").write_text(json.dumps(trace()))
            m = root/"manifest.json"
            m.write_text('[{"file":"traces/one.json","group":"baseline","pair":1}]')
            args = ["--nominal", ",".join(map(str, GOAL))]
            for path in (str(src), str(src/"*.json")):
                self.assertEqual(st.main(args+["--trace", path]), 0)
            out = root/"out"
            args += ["--index", str(m), "--out"]
            self.assertEqual(st.main(args+[str(out)]), 0)
            self.assertEqual({p.name for p in out.iterdir()}, {"runs.csv", "summary.json", "report.md"})
            self.assertIn("非完整 E3", (out/"report.md").read_text("utf8"))
            for bad in (out, Path(d).anchor+"forbidden-r13"):
                self.assertEqual(st.main(args+[str(bad)]), 1)
            with self.assertRaises(SystemExit) as ctx:
                st.main(["--help"])
            self.assertEqual(ctx.exception.code, 0)
            with self.assertRaises(SystemExit) as ctx:
                st.main([])
            self.assertEqual(ctx.exception.code, 2)
