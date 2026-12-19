"""隔离合成归档，源文件只读。"""
from contextlib import redirect_stdout
from hashlib import sha256
import io
import json
from pathlib import Path
import stat
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from tools import backup_runs as tool


class Backup(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        base = Path(temp.name)
        self.runs, self.dest = base/"runs", base/"backup"
        self.dest.mkdir()
        self.files = ["E4/synthetic/侧视图.png", "E4/synthetic/summary.json", "E1/synthetic/trace.jsonl"]
        for name in [*self.files, "other/skip"]:
            path = self.runs/name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(("synthetic "+name).encode())
            path.chmod(stat.S_IREAD)
            self.addCleanup(path.chmod, stat.S_IWRITE | stat.S_IREAD)
        (self.runs/"E2/empty").mkdir(parents=True)
        self.before = self.snapshot()
        self.addCleanup(self.assert_source_unchanged)

    def snapshot(self):
        return {p: (p.read_bytes(), p.stat().st_mtime_ns, p.stat().st_mode)
                for p in self.runs.rglob("*") if p.is_file()}

    def assert_source_unchanged(self):
        self.assertEqual(self.before, self.snapshot())

    def test_verified_and_exclusive(self):
        target = tool.backup(self.runs, self.dest, "synthetic")
        self.assertTrue((target/"E2/empty").is_dir())
        self.assertFalse((target/"other").exists())
        manifest = json.loads((target/"manifest.json").read_bytes())
        self.assertEqual(manifest["algorithm"], "sha256")
        self.assertEqual(set(manifest["files"]), set(self.files))
        for name in self.files:
            raw = (self.runs/name).read_bytes()
            self.assertEqual((target/name).read_bytes(), raw)
            self.assertEqual(manifest["files"][name], sha256(raw).hexdigest())
        self.assertRaises(FileExistsError, tool.backup, self.runs, self.dest, "synthetic")

    def test_dry_run_and_overlap(self):
        out = io.StringIO()
        with redirect_stdout(out):
            self.assertEqual(tool.main(["--runs", str(self.runs), "--backup", str(self.dest),
                                        "--dry-run"]), 0)
        self.assertEqual(len(out.getvalue().splitlines()), len(self.files))
        self.assertFalse(list(self.dest.iterdir()))
        for root, name in [(self.runs, "nested"), (self.runs/"E4", "x"), (self.dest, "../escape")]:
            self.assertRaises(ValueError, tool.backup, self.runs, root, name)

    def test_corrupt_copy_fails(self):
        with patch.object(tool.shutil, "copyfileobj", side_effect=lambda src, dst: dst.write(b"bad")):
            with self.assertRaisesRegex(ValueError, "不一致"):
                tool.backup(self.runs, self.dest, "synthetic")
        self.assertRaises(FileExistsError, tool.backup, self.runs, self.dest, "synthetic")
