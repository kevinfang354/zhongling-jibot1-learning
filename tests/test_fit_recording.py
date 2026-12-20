"""拟合导出只写临时目录，核对重读规划和原件。"""
from contextlib import redirect_stderr, redirect_stdout
from copy import deepcopy
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import smooth_motion as sm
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
        for threshold, count in [(0, 0), (10, 3)]:
            with redirect_stdout(io.StringIO()) as buf:
                output = self.out.with_name(f"result-{threshold}.json")
                self.assertEqual(fit.main([str(self.src), "--out", str(output), "--robust-p",
                                           str(threshold), "--fit-p", "4" if threshold else "0"]), 0)
            self.assertIn(f"标记 {count} 点", buf.getvalue())
            self.assertEqual(json.loads(output.read_bytes()), json.loads(self.original))
