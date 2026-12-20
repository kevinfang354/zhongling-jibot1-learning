"""拟合导出只写临时目录，核对重读规划和原件。"""
from contextlib import redirect_stderr, redirect_stdout
from copy import deepcopy
from dataclasses import replace
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import smooth_motion as sm
from tools import check_recording as check
from tools import fit_recording as fit


class FitRecording(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        self.src, self.out, self.ref = [root/name for name in ("synthetic.json", "fit.json", "clean.json")]
        values = [0]*5 + list(range(10, 210, 10)) + [200]*5
        self.rows = [[i*120, [1500, 1500+x, 1500, 1500, 1500, 1500]] for i, x in enumerate(values)]
        self.ref.write_text(json.dumps(dict(points=self.rows)))
        dirty = deepcopy(self.rows)
        dirty[12][1][2] += 22
        self.original = json.dumps(dict(synthetic=True, points=dirty)).encode()
        self.src.write_bytes(self.original)

    def test_cli_json_and_replan(self):
        proc = subprocess.run([sys.executable, "-X", "utf8", fit.__file__, str(self.src),
                               "--out", str(self.out), "--json", "--reference", str(self.ref)],
                              capture_output=True, encoding="utf-8", check=True)
        r = json.loads(proc.stdout)
        self.assertEqual((r["replaced_points"], r["replaced_axes"]), (1, 1))
        self.assertEqual((r["changes"][0]["axis"], r["changes"][0]["replacement"]), (2, 1500))
        self.assertEqual(r["deviation"], dict(max_p=22, median_p=0))
        self.assertGreater(r["reference"]["before"]["max_p"], 0)
        self.assertEqual(r["reference"]["after"]["max_p"], 0)
        self.assertEqual(r["after"], r["exported"])
        self.assertTrue(r["after"]["check_events"])
        self.assertTrue({"duration_ms", "max_v", "boundary_step", "reversals"} <= r["before"].keys())
        data = json.loads(self.out.read_text(encoding="utf-8"))
        self.assertTrue(data["synthetic"])
        self.assertEqual(data["points"], self.rows)
        _, events, _ = sm.plan(data["points"])
        sm.check_events(self.rows[0][1], events)
        self.assertEqual(self.src.read_bytes(), self.original)

    def test_fit_keeps_grid_and_holds(self):
        rows = deepcopy(self.rows)
        rows[12][1][2] += 5
        rows[1][1][4] -= 1
        self.src.write_text(json.dumps(rows))
        with redirect_stdout(io.StringIO()) as buf:
            self.assertEqual(fit.main([str(self.src), "--fit-p", "6", "--tier", "degraded",
                                       "--out", str(self.out), "--json"]), 0)
        report = json.loads(buf.getvalue())
        self.assertEqual(report["tier"], "degraded")
        self.assertEqual(report["strokes"][0]["after"], 2)
        self.assertEqual(report["replaced_points"], 0)
        self.assertIn(dict(index=12, ms=1440, axis=2, raw=1505, replacement=1500), report["exported_changes"])
        out = json.loads(self.out.read_text(encoding="utf-8"))["points"]
        self.assertEqual([r[0] for r in out], [r[0] for r in rows])
        self.assertEqual(out[:5], rows[:5])
        self.assertEqual(out[-5:], rows[-5:])
        self.assertEqual(out[12][1][2], 1500)
        self.assertTrue(sm.plan(out)[1])

    def test_cli_reports_base_protection_after_robust_replacement(self):
        rows = self.rows
        for _, pose in rows:
            pose[0] += (pose[1]-1500)//2
        rows[10][1][2] += 6
        dirty = deepcopy(rows)
        dirty[17][1][2] += 30
        self.src.write_text(json.dumps(dict(synthetic=True, points=dirty)))
        args = [str(self.src), "--robust-p", "12", "--fit-p", "4", "--out"]
        with redirect_stdout(io.StringIO()) as buf:
            self.assertEqual(fit.main(args + [str(self.out), "--json"]), 0)
        report = json.loads(buf.getvalue())
        detail, = report["strokes"]
        self.assertEqual(detail["fit_skipped"], "底座 000 指令变化")
        self.assertEqual(detail["fit_skipped_points"], 19)
        self.assertEqual(report["fit_skipped_points"], 19)
        self.assertEqual(report["replaced_points"], 1)
        self.assertEqual(json.loads(self.out.read_bytes())["points"], rows)
        with redirect_stdout(io.StringIO()) as buf:
            self.assertEqual(fit.main(args + [str(self.out.with_name("text.json"))]), 0)
        self.assertIn("跳过简化（底座 000 指令变化），保留候选拟删的 19 点", buf.getvalue())

    def test_no_overwrite(self):
        self.out.write_bytes(b"reserved")
        with redirect_stderr(io.StringIO()):
            for path in (self.out, self.src):
                self.assertNotEqual(fit.main([str(self.src), "--out", str(path)]), 0)
        self.assertEqual(self.src.read_bytes(), self.original)
        self.assertEqual(self.out.read_bytes(), b"reserved")

    def test_errors_leave_no_output(self):
        with redirect_stderr(io.StringIO()):
            for args in [[str(self.out.with_name("missing.json"))], [str(self.src), "--fit-p", "-2"],
                         [str(self.src), "--robust-p", "nan"], [str(self.src), "--fit-p", "inf"]]:
                self.assertNotEqual(fit.main(args+["--out", str(self.out)]), 0)
                self.assertFalse(self.out.exists())

    def test_disabled_and_skipped(self):
        data = json.loads(self.original)
        for i, delta in enumerate([30, -30, 30], 11):
            data["points"][i][1][2] = 1500+delta
        self.src.write_text(json.dumps(data))
        for threshold, count in [(0, 0), (10, 3)]:
            with redirect_stdout(io.StringIO()) as buf:
                output = self.out.with_name(f"result-{threshold}.json")
                self.assertEqual(fit.main([str(self.src), "--out", str(output), "--robust-p",
                                           str(threshold), "--fit-p", "4" if threshold else "0"]), 0)
            self.assertIn(f"标记 {count} 点", buf.getvalue())
            self.assertEqual(json.loads(output.read_bytes()), data)

    def test_two_stroke_synthetic_reference(self):
        for step in (10, 20):
            xy = [(0, 0)]*6 + [(step*i, 0) for i in range(1, 25)] + [(24*step, 0)]*6
            xy += [(24*step, step*i) for i in range(1, 25)] + [(24*step, 24*step)]*6
            clean = [[130*i, [1500, 1300+x, 1300+y, 1500, 1500, 1500]] for i, (x, y) in enumerate(xy)]
            dirty = deepcopy(clean)
            dirty[12][1][2] += 32
            dirty[38][1][1] += 30
            for i, delta in enumerate([30, 8, 14, 7], 20):
                dirty[i][1][2] += delta
            cfg = replace(sm.params_for(), robust_p=12)
            out, r = fit.compare(dict(synthetic=True, points=dirty), cfg, clean)
            self.assertEqual([d["skipped"] for d in r["strokes"]], ["", ""])
            self.assertEqual([(h["index"], h["deviation_p"]) for h in r["changes"]],
                             [(12, 32), (20, 23.5), (38, 30)])
            self.assertEqual(out["points"][20][1][2], 1306)
            self.assertLess(r["reference"]["after"]["max_p"], r["reference"]["before"]["max_p"])
            self.assertIn("阻尼回摆", [s["kind"] for s in check.analyze(dirty)["swings"]])
