"""实验·报告页签：只读快照与静态资源挂载。"""
import json
from pathlib import Path
import threading
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
import urllib.request
from http.server import ThreadingHTTPServer

import twin_report
import twin_server

ROOT = Path(__file__).resolve().parent.parent


def _listing(base: Path) -> list[tuple[str, bytes, int]]:
    return [(str(p.relative_to(base)), p.read_bytes(), p.stat().st_mtime_ns)
            for p in sorted(base.rglob("*")) if p.is_file()]


class SnapshotFixture(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.base = Path(temp.name)
        tables = self.base / "experiments" / "tables"
        tables.mkdir(parents=True)
        (tables / "C1_cost.csv").write_bytes(
            "\ufeffalpha,beta\n1,2\n3,4\n".encode("utf-8"))
        (tables / "C1_cost.md").write_text("# C1\n成本说明\n", encoding="utf-8")
        (tables / "C9_bad.csv").write_bytes(b"\xff\xfe\x00\x01")
        figures = self.base / "experiments" / "figures"
        figures.mkdir(parents=True)
        (figures / "curve.svg").write_text(
            '<svg xmlns="http://www.w3.org/2000/svg"><rect width="4" height="4"/></svg>',
            encoding="utf-8")
        run = self.base / "experiments" / "runs" / "E4" / "demo-1"
        run.mkdir(parents=True)
        (run / "summary.json").write_text(
            json.dumps({"status": "ok", "reason": "人工复核"}), encoding="utf-8")
        (run / "meta.json").write_text(
            json.dumps({"tags": {"pose": "P_home", "synthetic": True}}), encoding="utf-8")
        broken = self.base / "experiments" / "runs" / "E1" / "broken"
        broken.mkdir(parents=True)
        (broken / "summary.json").write_text("{not json", encoding="utf-8")
        for rel, text in [("docs/paper/tables/T1.md", "t"), ("docs/paper/a.md", "a"),
                          ("docs/reviews/r.md", "r"), ("docs/protocols/p.md", "p")]:
            path = self.base / rel
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(text, encoding="utf-8")

    def test_snapshot_fields_and_readonly(self):
        before = _listing(self.base)
        snap = twin_report.snapshot(self.base)
        self.assertEqual(_listing(self.base), before)
        json.dumps(snap, ensure_ascii=False)

        self.assertIsNone(snap["commit"])
        self.assertIsInstance(snap["dirty"], bool)
        self.assertEqual(snap["summary"], dict(
            tables=2, figures=1, runs=2, valid_runs=0, paper_tables=1))

        table, bad = snap["tables"]
        self.assertEqual(table["name"], "C1_cost")
        self.assertEqual(table["columns"], ["alpha", "beta"])
        self.assertEqual(table["rows"], 2)
        self.assertEqual(table["preview"], [["1", "2"], ["3", "4"]])
        self.assertFalse(table["truncated"])
        self.assertEqual(table["md"], "# C1\n成本说明\n")
        self.assertIsNone(table["error"])
        self.assertEqual(bad["name"], "C9_bad")
        self.assertIsNotNone(bad["error"])
        self.assertEqual(bad["rows"], 0)

        figure = snap["figures"][0]
        self.assertEqual(figure["file"], "curve.svg")
        self.assertIn("<svg", figure["svg"])
        self.assertFalse(figure["truncated"])

        by_id = {run["run_id"]: run for run in snap["runs"]}
        self.assertEqual(by_id["demo-1"]["experiment"], "E4")
        self.assertEqual(by_id["demo-1"]["status"], "ok")
        self.assertEqual(by_id["demo-1"]["reason"], "人工复核")
        self.assertEqual(by_id["demo-1"]["pose"], "P_home")
        self.assertTrue(by_id["demo-1"]["synthetic"])
        self.assertFalse(by_id["demo-1"]["vision"])
        self.assertFalse(by_id["demo-1"]["valid"])
        self.assertIn("缺文件 vision.json", by_id["demo-1"]["errors"])
        self.assertFalse(by_id["broken"]["valid"])
        self.assertTrue(any("summary.json" in e for e in by_id["broken"]["errors"]))
        self.assertTrue(any("meta.json" in e for e in by_id["broken"]["errors"]))

        self.assertEqual(snap["paper_tables"], ["T1.md"])
        self.assertEqual(snap["documents"], [
            "docs/paper/a.md", "docs/reviews/r.md", "docs/protocols/p.md"])

    def test_table_preview_truncated(self):
        path = self.base / "experiments" / "tables" / "big.csv"
        rows = twin_report.MAX_TABLE_ROWS + 7
        path.write_text("x\n" + "".join(f"{i}\n" for i in range(rows)), encoding="utf-8")
        entry = next(t for t in twin_report.snapshot(self.base)["tables"] if t["name"] == "big")
        self.assertEqual(entry["rows"], rows)
        self.assertEqual(len(entry["preview"]), twin_report.MAX_TABLE_ROWS)
        self.assertTrue(entry["truncated"])
        self.assertEqual(entry["preview"][0], ["0"])
        self.assertEqual(entry["preview"][-1], [str(twin_report.MAX_TABLE_ROWS - 1)])

    def test_empty_base(self):
        with TemporaryDirectory() as empty:
            snap = twin_report.snapshot(Path(empty))
        self.assertEqual(snap["tables"], [])
        self.assertEqual(snap["figures"], [])
        self.assertEqual(snap["runs"], [])
        self.assertEqual(snap["documents"], [])
        self.assertEqual(snap["summary"], dict(
            tables=0, figures=0, runs=0, valid_runs=0, paper_tables=0))


class RealRepository(unittest.TestCase):
    def test_current_artifacts_listed(self):
        snap = twin_report.snapshot(ROOT)
        names = {t["name"] for t in snap["tables"]}
        self.assertTrue({"C1_cost", "C2_power", "C3_observability"} <= names)
        for table in snap["tables"]:
            self.assertIsNone(table["error"], table["name"])
            self.assertTrue(table["columns"], table["name"])
        self.assertIn("endpoints.md", snap["paper_tables"])
        self.assertTrue(any(d.startswith("docs/paper/") for d in snap["documents"]))
        self.assertEqual(snap["summary"]["valid_runs"],
                         sum(1 for run in snap["runs"] if run["valid"]))


class ReportRoute(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.server = ThreadingHTTPServer(("127.0.0.1", 0), twin_server.Handler)
        cls.thread = threading.Thread(target=cls.server.serve_forever, daemon=True)
        cls.thread.start()
        cls.base = f"http://127.0.0.1:{cls.server.server_port}"

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()
        cls.server.server_close()

    def test_api_report_returns_snapshot(self):
        payload = {"notice": "只读", "generated_at": "2026-01-01T00:00:00+00:00",
                   "commit": "abc1234", "dirty": False, "tables": [], "figures": [],
                   "runs": [], "paper_tables": [], "documents": [],
                   "summary": dict(tables=0, figures=0, runs=0, valid_runs=0, paper_tables=0)}
        with patch.object(twin_server.twin_report, "snapshot", return_value=payload) as snap:
            with urllib.request.urlopen(self.base + "/api/report") as resp:
                self.assertEqual(resp.status, 200)
                self.assertEqual(resp.headers["Content-Type"], "application/json; charset=utf-8")
                self.assertEqual(resp.headers["Cache-Control"], "no-store")
                self.assertEqual(json.loads(resp.read().decode("utf-8")), payload)
        snap.assert_called_once_with(twin_server.BASE)

    def test_static_assets_served(self):
        for name, needle in [("/report.js", "/api/report"), ("/report.css", "#reportWorkspace"),
                             ("/", 'id="reportTab"'), ("/", 'id="reportWorkspace"')]:
            with self.subTest(name=name):
                with urllib.request.urlopen(self.base + name) as resp:
                    self.assertEqual(resp.status, 200)
                    text = resp.read().decode("utf-8")
                self.assertIn(needle, text)


class FrontendContract(unittest.TestCase):
    def test_report_tab_wiring(self):
        html = (ROOT / "twin_ui" / "index.html").read_text(encoding="utf-8")
        js = (ROOT / "twin_ui" / "report.js").read_text(encoding="utf-8")
        self.assertIn('/report.css', html)
        self.assertIn('/report.js', html)
        self.assertIn('id="reportTab"', html)
        self.assertIn('id="reportWorkspace"', html)
        self.assertLess(html.index('/report.css'), html.index('</head>'))
        self.assertGreater(html.index('/report.js'), html.index('/endpoint.js'))
        self.assertIn('fetch("/api/report"', js)
        self.assertIn('textContent', js)
        self.assertNotIn('innerHTML', js)


if __name__ == "__main__":
    unittest.main()
