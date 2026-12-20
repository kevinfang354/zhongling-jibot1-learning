"""示教体检只读回归。"""
from contextlib import redirect_stderr, redirect_stdout
import io
import json
from pathlib import Path
import tempfile
import unittest

from tools import check_recording as check


def recording(values):
    return [[100*i, [1500, 1500+x, 1500, 1500, 1500, 1500]] for i, x in enumerate(values)]


class CheckRecording(unittest.TestCase):
    def test_noise(self):
        r = check.analyze(recording([0, -1, 1, 0, 0, 10, 20, 30, 40, 40, 41, 39, 40]))
        self.assertEqual(r["conclusion"], "干净")
        self.assertEqual(r["noise_p"], [0, 2, 0, 0, 0, 0])
        self.assertEqual(r["longest_hold_ms"], 400)
        self.assertEqual(r["dt_ms"], dict(min=100, median=100, max=100))

    def test_spike_and_time_interpolation(self):
        rows = recording([0, 10, 20, 55, 40, 50, 60])
        s = max(check.analyze(rows)["spikes"], key=lambda item: item["deviation_p"])
        self.assertEqual((s["axis"], s["ms"], s["raw"], s["interp"], s["deviation_p"]),
                         (1, 300, 1555, 1530, 25))
        rows[3][0] = 350
        self.assertEqual(check.analyze(rows, 20)["spikes"][0]["interp"], 1535)

    def test_damping_and_reversal(self):
        r = check.analyze(recording([0, 10, 40, 26, 32, 42, 52]))
        self.assertEqual(r["swings"], [dict(stroke=1, axis=1, kind="阻尼回摆", start_ms=100,
                                            end_ms=400, amplitude_p=30)])
        r = check.analyze(recording([0, 10, 30, 25, 19, 40]))
        self.assertEqual(r["swings"][0]["amplitude_p"], 11)

    def test_ends_and_short_hold_are_protected(self):
        rows = recording([50, 20, 10, 0, 0, 0, 40, 80, 120])
        r = check.analyze(rows)
        self.assertEqual(len(r["strokes"]), 1)
        self.assertFalse(r["spikes"])

    def test_cli_read_only(self):
        with tempfile.TemporaryDirectory() as tmp:
            src, out = Path(tmp)/"synthetic.json", Path(tmp)/"result.json"
            raw = json.dumps(dict(points=recording([0, 10, 45, 30, 40]))).encode()
            src.write_bytes(raw)
            with redirect_stdout(io.StringIO()) as buf:
                self.assertEqual(check.main([str(src), "--out", str(out), "--json"]), 0)
            r = json.loads(buf.getvalue())
            self.assertEqual(r, json.loads(out.read_text(encoding="utf-8")))
            self.assertGreater(r["candidate_count"], 0)
            with redirect_stderr(io.StringIO()):
                self.assertNotEqual(check.main([str(src), "--out", str(src)]), 0)
            self.assertEqual(src.read_bytes(), raw)

    def test_bad_input(self):
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp)/"synthetic.json"
            for data in ["{", "{}", "[[0,[]]]", json.dumps(recording([0, 1001])),
                         json.dumps(recording([0, 10])[::-1]), json.dumps(recording([0])*2),
                         json.dumps(recording([0, 10, 20])[:1]+[[100, [1500]*5]])]:
                src.write_text(data, encoding="utf-8")
                with redirect_stderr(io.StringIO()) as buf:
                    self.assertNotEqual(check.main([str(src)]), 0)
                self.assertIn("失败", buf.getvalue())

    def test_real_structure(self):
        path = check.BASE / "teach_recording.json"
        if not path.is_file():
            self.skipTest("未附实录")
        report = check.analyze(check.read_recording(path)["points"])
        self.assertTrue({"holds", "strokes", "spikes", "swings", "dt_ms"} <= report.keys())
        self.assertEqual(len(report["travel_p"]), 6)
