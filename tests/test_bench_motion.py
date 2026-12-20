"""合成录制基准。"""
from contextlib import redirect_stdout, redirect_stderr
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
from tools import bench_motion as b


class Bench(unittest.TestCase):
    def test_overlap(self):
        events = [(0, [(0, 1500, 300), (1, 1510, 200)]),
                  (175, [(1, 1520, 100)]), (270, [(1, 1510, 100)])]
        self.assertEqual(b.overlap_stats(events), dict(overlaps=2, overlap_ms=30, mixed_base=1, min_gap=-25))
        self.assertIsNone(b.overlap_stats(events[:1])["min_gap"])

    def test_boundaries(self):
        start = [1500]*6
        events = [(0, [(1, 1510, 100)]), (100, [(1, 1490, 100)])]
        self.assertEqual(b.event_boundary_steps(start, events, 200), 300)
        t = np.arange(401)
        q = np.zeros((401, 6))
        q[:, 1] = np.interp(t, [0, 100, 300, 400], [0, 10, 10, -10])
        stats = b.motion_stats(t, q)[1]
        self.assertAlmostEqual(stats["max_v"], 200)
        self.assertEqual((stats["reversals"], stats["micro_stops"], stats["micro_stop_ms"]), (1, 1, 199))

    def test_profiles(self):
        recording = [[i*600, [1500+j, 1500+2*j, 1500-j, 1500, 1500, 1500+j]]
                     for i, j in enumerate([0, 0, 15, 30, 45, 60, 60, 60, 45, 30, 15, 0, 0])]
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()) as buf:
            path = Path(tmp)/"synthetic.json"
            path.write_text(json.dumps(dict(points=recording)))
            args = ["bench", "--recording", str(path), "--json", "--profiles",
                    "dense:1,native,stream,stream:degraded,stream:fragile"]
            with patch("sys.argv", args), patch.object(b.smooth_motion, "PARAMS_FILE", Path(tmp)/"none"):
                self.assertEqual(b.main(), 0)
            rows = json.loads(buf.getvalue())
            self.assertEqual([r["label"] for r in rows], ["dense:1", "native", "stream:standard",
                                                          "stream:degraded", "stream:fragile"])
            for r in rows[2:]:
                self.assertLess(r["duration_ms"], min(x["duration_ms"] for x in rows[:2]))
                self.assertEqual(r["overlaps"], 0)
            with self.assertRaises(ValueError):
                b.bench_one(recording, "unknown")

    def test_missing(self):
        with tempfile.TemporaryDirectory() as tmp, redirect_stderr(io.StringIO()), patch(
                "sys.argv", ["bench", "--recording", str(Path(tmp)/"missing")]):
            self.assertEqual(b.main(), 2)
