"""临时目录内的端到端合成采集、独立标尺与出表。"""
from contextlib import redirect_stdout
import csv
import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
from xml.etree import ElementTree

from experiments.analysis import e4
from experiments.recorder import dump
from experiments.validate_run import validate
from test_collect_e4 import SyntheticLink, capture, data
from test_e4_measure import annotate
from tools import e4_finalize as final, e4_fk


def snapshot(base):
    return {p: p.read_bytes() for p in base.rglob("*") if p.is_file()}


class Assembly(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.base = Path(temp.name)

    def make(self, i=0, change=None):
        faults = {2: b"#001P1503!", 6: b"#001P1499!"}
        for start in range(3, 63, 12):
            for k in (0, 4, 8):
                faults[start+k] = f"#002P{1500+i*10:04d}!".encode()
        link = SyntheticLink(fault=faults)
        folder, ok = capture(self.base, link, f"P{i}")
        self.assertTrue(ok)
        marks = annotate(folder)
        d = data(folder, "marks.json")
        for f in d["frames"]:
            del f["firmware_mm"], f["cad_mm"]
        if change:
            change(d)
        marks.write_text(json.dumps(d), "utf8")
        return folder, marks

    def test_six_poses_to_tables(self):
        out = self.base/"result"
        all_runs = [self.make(i) for i in range(6)]
        before = snapshot(self.base)
        for i, (folder, marks) in enumerate(all_runs):
            result = final.finalize(folder, marks, out=out if i == 5 else None)
            self.assertEqual(validate(folder, "E4"), [])
            vision = data(folder, "vision.json")
            self.assertTrue(vision["synthetic"])
            pulses = [1500]*6
            pulses[2] += i*10
            self.assertEqual(vision["fk"]["frames"][0]["pulses"], pulses)
            self.assertEqual(vision["frames"][0]["ruler_mm"], 40)
            height = vision["frames"][0]["firmware_mm"]
            if i:
                self.assertLess(height, previous)
            else:
                self.assertEqual(height, 480)
            previous = height
        self.assertIn("达到预注册判据", result)
        self.assertTrue((out/"tables/E4_height.md").is_file())
        self.assertFalse((self.base/"tables").exists())
        with (out/"tables/E4_height.csv").open(encoding="utf8") as f:
            self.assertEqual(len(list(csv.DictReader(f))), 30)
        ElementTree.parse(out/"figures/E4_height.svg")
        self.assertTrue(e4.run(self.base)[0])
        self.assertEqual(before, {p: p.read_bytes() for p in before})

    def test_missing_poses_and_exclusive_write(self):
        folder, marks = self.make()
        before = snapshot(self.base)
        with self.assertRaisesRegex(ValueError, "姿态"):
            final.finalize(folder, marks, analyze=True)
        self.assertEqual(before, snapshot(self.base))
        final.finalize(folder, marks)
        before = snapshot(self.base)
        with redirect_stdout(io.StringIO()):
            self.assertNotEqual(final.main([str(folder), str(marks)]), 0)
        self.assertEqual(before, snapshot(self.base))

    def test_visual_confirmation_and_isolation(self):
        for change in (lambda d: d.pop("same_plane"), lambda d: d.update(fixed_view=1),
                       lambda d: d.update(clearance_verified=False), lambda d: d.pop("synthetic"),
                       lambda d: d["frames"].pop()):
            folder, marks = self.make(change=change)
            before = snapshot(folder)
            self.assertRaises(ValueError, final.finalize, folder, marks)
            self.assertEqual(before, snapshot(folder))

    def test_failed_and_invalid_trace(self):
        folder, ok = capture(self.base, SyntheticLink(fault={2: b""}))
        self.assertFalse(ok)
        before = snapshot(folder)
        with self.assertRaisesRegex(ValueError, "summary"):
            final.finalize(folder, folder/"absent.json")
        self.assertEqual(before, snapshot(folder))
        folder, marks = self.make()
        trace = folder/"trace.jsonl"
        trace.write_bytes(trace.read_bytes().split(b"\n", 1)[1])
        before = snapshot(folder)
        self.assertRaises(ValueError, final.finalize, folder, marks)
        self.assertEqual(before, snapshot(folder))

    def test_fk_crosscheck_and_postwrite_failure(self):
        folder, marks = self.make()
        wrong, right = folder/"wrong.json", folder/"fk.json"
        dump(wrong, e4_fk.heights([[1501]*6]*5))
        dump(right, e4_fk.heights([[1500]*6]*5))
        with self.assertRaisesRegex(ValueError, "FK"):
            final.finalize(folder, marks, fk=wrong)
        self.assertFalse((folder/"vision.json").exists())
        with patch("experiments.validate_run.validate", return_value=["synthetic 异常"]), \
                self.assertRaisesRegex(ValueError, "写后校验"):
            final.finalize(folder, marks, fk=right)
        self.assertTrue((folder/"vision.json").is_file())
        self.assertRaises(FileExistsError, final.finalize, folder, marks)
