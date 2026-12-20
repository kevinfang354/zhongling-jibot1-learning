"""合成录制的覆盖与实际计划分开检验。"""
from contextlib import redirect_stdout, redirect_stderr
from io import StringIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from test_axis_bias import synthetic
from test_smooth_bias import track
from tools import audit_bias_route as route


class Audit(unittest.TestCase):
    def test_covered(self):
        result = route.audit(track(2, 2150, 2050), synthetic(), plan=True)
        self.assertEqual(result["axes"]["002"]["margin_p"], [75, 25])
        self.assertEqual(result["axes"]["002"]["status"], "覆盖")
        self.assertEqual(result["axes"]["002"]["negative"], [[1994, 2175]])
        self.assertEqual(result["axes"]["003"]["status"], "无表")
        self.assertEqual(result["plan"]["bias_compensation"]["gated"], {"002": 1})
        self.assertEqual(result["plan"]["final"]["002"]["delta_p"], -17)
        self.assertIsNone(result["plan"]["final"]["000"]["sent"])

    def test_trim_and_inverse(self):
        table = synthetic()
        v = route.audit(track(2, 2190, 1980), table, plan=True)
        self.assertEqual(v["axes"]["002"]["status"], "越界")
        self.assertEqual(v["axes"]["002"]["trim_p"], [14, 15])
        self.assertEqual(v["plan"]["bias_compensation"]["axes"]["002"], "轨迹超出覆盖")
        v = route.audit(track(2, 2080, 1980), table, plan=True)
        self.assertIn("无整数解", v["axes"]["002"]["status"])
        self.assertEqual(v["plan"]["bias_compensation"]["axes"]["002"], "无覆盖内整数解")
        table["axes"]["002"]["bias_pos"] = [0, 400, 320]
        v = route.coverage(table, 2, [2000, 2070])
        self.assertGreater(len(v["both"]), 1)
        self.assertLess(v["retain"][1]-v["retain"][0], 3)

    def test_raw_extremum_and_rejection(self):
        points = track(2, 2150, 2050)
        points.insert(1, [250, [1500, 1500, 2180, 1500, 1500, 1500]])
        v = route.audit(points, synthetic(), plan=True)["axes"]["002"]
        self.assertLess(v["s_curve"][1], v["raw"][1])
        self.assertEqual(v["status"], "越界")
        failed = route.audit(track(2, 2150, 2070), synthetic(), plan=True, gate=0)
        self.assertFalse(failed["plan"]["ok"])
        self.assertIn("弦偏差", route.render(failed))
        with self.assertRaises(ValueError):
            route.audit(points, {"schema": 1, "axes": {}})

    def test_cli(self):
        with TemporaryDirectory() as tmp, redirect_stderr(StringIO()), redirect_stdout(StringIO()) as output:
            root = Path(tmp)
            rec = root/"points.json"
            raw = json.dumps(track(2, 2150, 2050))
            rec.write_text(raw)
            args = [str(rec), "--json", "--plan"]
            for key, curve in synthetic()["axes"].items():
                path = root/(key+".json")
                path.write_text(json.dumps(dict(schema=1, axes={key: curve})))
                args += ["--table", str(path)]
            out = root/"audit"
            self.assertEqual(route.main(args+["--out", str(out)]), 0)
            data = json.loads(output.getvalue())
            self.assertEqual(data, json.loads((out/"summary.json").read_bytes()))
            self.assertIn("positive", data["axes"]["001"])
            self.assertIn("negative", data["axes"]["002"])
            self.assertEqual(rec.read_text(), raw)
            for extra in (["--table", str(path)], ["--out", str(out)], ["--out", root.anchor+"forbidden-r13"],
                          ["--table", str(root/"missing")], ["--bias-gate-p", "nan"]):
                self.assertEqual(route.main(args+extra), 1)
            rec.write_text(json.dumps({"points": json.loads(raw)}))
            self.assertEqual(route.main(args), 0)
