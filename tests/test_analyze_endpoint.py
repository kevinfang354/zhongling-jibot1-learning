"""合成数据，不依赖上机日志。"""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import tempfile
import unittest

from tools import analyze_endpoint as ep


def trace():
    rows = [[0, "target", a, 1500, 300] for a in (0, 1, 2)]
    for t in (800, 900, 1000):
        rows.extend([[t, "endpoint", 1, 1485, None], [t, "endpoint", 2, 1524, None]])
    return dict(columns=ep.COLUMNS, samples=rows)


class Endpoint(unittest.TestCase):
    def test_response(self):
        data = trace()
        rows = data["samples"]
        rows.extend([[1100, "target", 1, 1515, 180], [1100, "target", 2, 1476, 288]])
        for t in (1900, 2000, 2100):
            rows.extend([[t, "endpoint", 0, 1375 if t == 2000 else 1500, None],
                         [t, "endpoint", 1, 1486, None], [t, "endpoint", 2, 1502, None]])
        rows.extend([[2200, "target", 1, 1514, 180], [3000, "endpoint", 1, 1500, None]])
        axes = ep.analyze(data)["axes"]
        self.assertEqual(axes["000"]["after"][0]["outliers"], [[2000, 1375]])
        self.assertEqual(axes["001"]["frames"][0]["verdict"], "几乎无响应")
        self.assertEqual(axes["001"]["frames"][1]["delta"], 14)
        frame = axes["002"]["frames"][0]
        self.assertEqual((frame["delta"], frame["residual"]), (-22, 2))

    def test_legacy_missing(self):
        data = trace()
        data["samples"] = [[0, "target", 1, 1500, 300], [250, "read", 1, 1484, None],
                           [1200, "target", 1, 1516, 192]]
        frame = ep.analyze(data)["axes"]["001"]["frames"][0]
        self.assertIsNone(frame["delta"])
        self.assertEqual(frame["verdict"], "缺回读")

    def test_cli(self):
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()) as output:
            path = Path(tmp) / "synthetic.json"
            path.write_text(json.dumps(trace()))
            ep.main([str(path), "--json"])
            report = json.loads(output.getvalue())
            self.assertEqual(report["status"], "没有补发帧")
            self.assertEqual(report["axes"]["002"]["verdict"], "超限")

    def test_bad(self):
        for rows in ([], [[1]], [[0, "target", 6, 1000, 100]], [[0, "target", 1, None, 0]]):
            with self.assertRaises(ValueError):
                ep.analyze(dict(columns=ep.COLUMNS, samples=rows))
