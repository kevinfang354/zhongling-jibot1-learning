import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from tools import rehearse_e4 as r


def protected():
    return {name: r.snapshot(r.ROOT/name) for name in (
        "experiments/runs", "experiments/tables", "experiments/figures",
        "docs/paper/tables", "experiments/E0")}


class Rehearsal(unittest.TestCase):
    def test_offline_matrix(self):
        before = protected()
        with TemporaryDirectory() as tmp, patch.object(r.preflight, "open_link", side_effect=AssertionError):
            out = Path(tmp)
            status = r.main(["--out", tmp])
            result = json.loads((out/"report.json").read_bytes())
            self.assertEqual(status, 0, result["steps"])
            self.assertTrue(result["passed"])
            self.assertEqual(len(result["steps"]), 16)
            frames = [f.encode() for group in result["queries"].values() for f in group]
            self.assertEqual(len(frames), result["count"])
            self.assertEqual(set(frames), r.QUERIES)
            self.assertEqual(frames.count(b"$BUS:000!"), 5)
            self.assertIn("synthetic", (out/"report.md").read_text("utf8"))
            self.assertRaises(ValueError, r.rehearse, out)
        self.assertEqual(before, protected())

    def test_fail_closed(self):
        link = r.Link()
        self.assertRaises(ValueError, link.write, b"invalid")
        self.assertEqual(link.sent, [])
        for name in ("experiments", "docs"):
            self.assertRaisesRegex(ValueError, "正式目录", r.rehearse, r.ROOT/name)
