import json
from pathlib import Path
import tempfile
import unittest

from tools.export_paper_assets import ROOT, export


class PaperAssets(unittest.TestCase):
    def test_historical(self):
        with tempfile.TemporaryDirectory() as tmp:
            dest = Path(tmp)
            export(ROOT / "experiments", dest, True)
            for name in ("endpoints", "response", "holdout"):
                for ext in ("md", "tex"):
                    text = (dest / f"{name}.{ext}").read_text(encoding="utf8")
                    self.assertIn("E0 历史示例", text)
                    self.assertIn("E0-1797224091198415700", text)

    def test_synthetic_inventory_and_orphan(self):
        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp)
            run = base / "runs/E3/synthetic_1"
            run.mkdir(parents=True)
            meta = dict(experiment="E3", run_id=run.name)
            (run / "meta.json").write_text(json.dumps(meta))
            (run / "summary.json").write_text(json.dumps(dict(status="aborted", reason="A|B%")))
            dest = base / "out"
            export(base, dest, True)
            self.assertIn("A&#124;B%", (dest / "runs.md").read_text(encoding="utf8"))
            self.assertIn(r"synthetic\_1", (dest / "runs.tex").read_text(encoding="utf8"))
            (base / "tables").mkdir()
            (base / "tables/data.csv").write_text("run_id,value\nmissing,42\n")
            self.assertRaises(ValueError, export, base, dest)
            (run / "meta.json").write_text(json.dumps(dict(meta, tags={"synthetic": True})))
            with self.assertRaisesRegex(ValueError, "合成数据"):
                export(base, dest)
