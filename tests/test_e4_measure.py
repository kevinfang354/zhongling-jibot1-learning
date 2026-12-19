import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

from PIL import Image, ImageDraw

from experiments.analysis import e4
from experiments.recorder import Recorder, digest, dump
from experiments.validate_run import validate
from tools.measure_e4 import CHECKS, measure


def annotate(root):
    frames = []
    for s, y in zip(e4.TIMES, (50, 52, 48, 50, 60)):
        im = Image.new("L", (80, 150), 255)
        draw = ImageDraw.Draw(im)
        for x, v in [(10, 130), (10, 30), (50, y)]:
            draw.line((x, v, x+10, v), fill=0)
        name = f"synthetic-{s}.png"
        im.save(root/name)
        frames.append(dict(s=s, image=name, zero=[130, .5], upper=[30, .5], tip=[y, 1],
                           firmware_mm=55, cad_mm=62))
    source = root/"marks.json"
    dump(source, dict.fromkeys(CHECKS, True) | dict(synthetic=True, span_mm=50, frames=frames))
    return source


class Heights(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.source = annotate(self.root)

    def test_scale_sign_bound_and_exclusive_output(self):
        before = {p: p.read_bytes() for p in self.root.iterdir()}
        v = measure(self.source)
        self.assertEqual(v["mm_per_px"], .5)
        self.assertEqual([f["delta_ruler_mm"] for f in v["frames"]], [0, -1, 1, 0, -5])
        self.assertAlmostEqual(v["uncertainty_mm"], 83.5*50/99-41)
        cmd = [sys.executable, "-m", "tools.measure_e4", str(self.source), "--run", str(self.root)]
        subprocess.run(cmd, check=True)
        path = self.root/"vision.json"
        self.assertEqual(json.loads(path.read_bytes()), v)
        before[path] = path.read_bytes()
        self.assertNotEqual(subprocess.run(cmd, capture_output=True).returncode, 0)
        self.assertEqual(before, {p: p.read_bytes() for p in self.root.iterdir()})

    def test_required(self):
        raw = self.source.read_bytes()
        for key in CHECKS:
            for value in (None, False, 1, "true"):
                d = json.loads(raw)
                d[key] = value
                if value is None:
                    del d[key]
                self.source.write_text(json.dumps(d))
                with self.assertRaisesRegex(ValueError, key):
                    measure(self.source)
        for key, value in [("tip", [30, 0]), ("upper", [130, 1]), ("firmware_mm", 17),
                           ("s", False), ("image", "../outside.png"), ("cad_mm", None)]:
            d = json.loads(raw)
            d["frames"][0][key] = value
            self.source.write_text(json.dumps(d))
            with self.assertRaises(ValueError):
                measure(self.source)

    def test_batch(self):
        points = [[0, [1500]*6]]
        for i in range(6):
            tags = dict(batch="synthetic", synthetic=True, condition="test", pose=str(i), power="test")
            meta = dict(experiment="E4", settings={"synthetic": True}, tags=tags, ipv="synthetic",
                        started_at="2026-01-01T00:00:00Z", commit="a"*40, dirty=False,
                        recording_sha256=digest(points))
            with Recorder(self.root/"runs/E4", f"synthetic-{i}", meta) as r:
                dump(r.path/"recording.json", points)
                for s in e4.TIMES:
                    for j in e4.AXES:
                        for _ in range(3):
                            r.event("read", j, 1500, sample_s=s, t_ms=s*1000+r.seq)
                r.finish(dict(status="ok", safety_ok=True, estop=False), measure(annotate(r.path)))
            self.assertEqual(validate(r.path, "E4"), [])
        ok, report = e4.run(self.root)
        self.assertTrue(ok, report)
