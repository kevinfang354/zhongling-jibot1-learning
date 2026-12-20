"""合成轨迹的窗口、整定和命令行。"""
from contextlib import redirect_stdout, redirect_stderr
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from tools import tune_motion as t
from tools.analyze_endpoint import COLUMNS


class Tune(unittest.TestCase):
    def test_stalls(self):
        cmds = [(0, 1600, 1000), (1000, 1600, 1000)]
        reads = [(ms, 1500+min(ms, 300)//10) for ms in range(0, 2001, 50)]
        stats = t.measure_axis(1500, cmds, reads, stream=True)
        self.assertEqual(stats["stalls"], [[300, 1000]])
        self.assertFalse(t.measure_axis(1500, [(0, 1500, 2000)], reads)["stalls"])
        self.assertEqual(t.clean_reads([(0, 1500), (50, 1375), (100, 1500)])[1][1], 1500)

    def test_fit(self):
        cmds = [(i*500, p, 500) for i, p in enumerate([1600, 1400, 1500, 1600, 1450, 1500])]
        reads = [(ms, 1500 + 0.75*(t.lane_value(1500, cmds, ms-120)-1500)) for ms in range(0, 3001, 40)]
        stats = t.measure_axis(1500, cmds, reads, stream=True)
        self.assertEqual(stats["lag_ms"], 120)
        self.assertAlmostEqual(stats["gain"], 0.75)
        self.assertIsNone(t.stream_fit(1500, cmds, reads[::6]))

    def test_noise(self):
        reads = [(i*50, 1500+i%2) for i in range(21)]
        self.assertAlmostEqual(t.measure_axis(1500, [(0, 1500, 1000)], reads)["noise"], 2**-0.5)

    def test_tiers(self):
        def rec(stall, gain, lag):
            return t.recommend({1: dict(travel=500, stall_ms=stall, move_ms=1000, gain=gain,
                                       lag_ms=lag, p90=0, settle=0, noise=0)})
        self.assertEqual(rec(50, .85, 150)["tier"], "standard")
        self.assertEqual(rec(150, .65, 250)["tier"], "degraded")
        for args in [(151, .65, 250), (150, .64, 250), (150, .65, 251)]:
            self.assertEqual(rec(*args)["tier"], "fragile")
        low = rec(0, .2, 0)
        self.assertEqual(low["analysis"]["extra"], .5)
        self.assertGreaterEqual(min(low["deadband"]), 2)
        self.assertEqual(low["v"][1], t.smooth_motion.params_for("fragile").v[1]/2)

    def test_cli(self):
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()) as buf, redirect_stderr(io.StringIO()):
            path, out = Path(tmp)/"synthetic.json", Path(tmp)/"params.json"
            rows = [[0, "target", 1, 1600, 1000]]
            rows += [[i*50, "read", 1, 1500+i*5, None] for i in range(21)]
            rows += [[2000, "target", 1, 1620, 240], [3000, "read", 1, 1598, None]]
            path.write_text(json.dumps(dict(columns=COLUMNS, samples=rows)))
            with patch("sys.argv", ["tune", "--trace", str(path), "--json", "--out", str(out), "--write"]):
                self.assertEqual(t.main(), 0)
                data = json.loads(buf.getvalue())
                self.assertEqual(data, json.loads(out.read_text(encoding="utf8")))
                self.assertEqual(data["tier"], t.smooth_motion.load_params(out).tier)
                self.assertEqual(data["analysis"]["axes"]["001"]["frames"], 1)
                path.write_text("{}")
                self.assertEqual(t.main(), 2)
