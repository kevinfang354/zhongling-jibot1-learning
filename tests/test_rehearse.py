import json
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from tools import rehearse as rh
from tools.export_paper_assets import inventory


def originals():
    return {p: sha256(p.read_bytes()).digest() for folder in
            ("experiments/runs", "experiments/tables", "experiments/figures", "docs/paper/tables")
            for p in (rh.ROOT/folder).rglob("*") if p.is_file()}


class Rehearsal(unittest.TestCase):
    def test_isolated_pipeline(self):
        before = originals()
        with TemporaryDirectory() as tmp:
            base = Path(tmp)
            report = rh.rehearse(base)
            self.assertEqual(report, json.loads((base/"report.json").read_bytes()))
            self.assertIs(report["synthetic"], True)
            self.assertEqual(set(report["plans"]), set(rh.PARAMS))
            self.assertEqual(set(report["analyses"]), set(rh.MODULES))
            self.assertEqual(len(report["exports"]), 6)
            for exp, count in report["validated"].items():
                folders = list((base/"runs"/exp).iterdir())
                self.assertEqual(len(folders), count)
                for folder in folders:
                    self.assertIs(json.loads((folder/"meta.json").read_bytes())["tags"]["synthetic"], True)
                    self.assertIs(json.loads((folder/"summary.json").read_bytes())["synthetic"], True)
                    v = json.loads((folder/"vision.json").read_bytes())
                    if v:
                        self.assertIs(v["synthetic"], True)
                    if exp == "E4":
                        for frame in v["frames"]:
                            self.assertEqual(sha256((folder/frame["image"]).read_bytes()).hexdigest(),
                                             frame["sha256"])
            for sub in ("tables", "figures", "paper/tables"):
                paths = list((base/sub).iterdir())
                self.assertTrue(paths)
                for path in paths:
                    self.assertIn("synthetic", path.read_text("utf8"))
            with self.assertRaisesRegex(ValueError, "合成数据"):
                inventory(base)
            with self.assertRaisesRegex(ValueError, "为空"):
                rh.rehearse(base)
        self.assertEqual(before, originals())

    def test_refuse_official(self):
        for name in ("experiments/runs", "experiments/figures", "experiments/tables", "docs/paper"):
            with self.assertRaisesRegex(ValueError, "正式目录"):
                rh.rehearse(rh.ROOT/name)
