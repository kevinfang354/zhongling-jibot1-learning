"""仅在临时目录补齐 synthetic 录制，历史 E0 始终只读。"""
import ast
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

from experiments import contract as c
from experiments.recorder import BASE, digest
from experiments.validate_run import validate
from test_preregistered import synthetic


def fixture(base, n):
    synthetic(base, n, single=True)
    folder = next((base/"runs"/f"E{n}").iterdir())
    points = [[0, [1500]*6]]
    (folder/"recording.json").write_text(json.dumps(points))
    change(folder, "meta.json", lambda x: x.update(recording_sha256=digest(points)))
    return folder


def change(folder, name, fn):
    path = folder/name
    lines = path.read_text("utf8").splitlines()
    rows = [json.loads(line) for line in lines] if name.endswith("jsonl") else [json.loads(path.read_text("utf8"))]
    fn(rows[0])
    path.write_text("\n".join(map(json.dumps, rows)), encoding="utf8")


def hashes(folder):
    return {f: sha256(f.read_bytes()).digest() for f in folder.iterdir()}


class Contract(unittest.TestCase):
    def test_valid_and_read_only(self):
        for n in range(1, 7):
            with self.subTest(n=n), TemporaryDirectory() as tmp:
                folder = fixture(Path(tmp), n)
                before = hashes(folder)
                self.assertEqual(validate(folder), [])
                self.assertEqual(before, hashes(folder))
        for folder in (BASE/"E0").iterdir():
            self.assertEqual(validate(folder), [])

    def test_faults(self):
        for name, mutate, message in [
            ("meta.json", lambda x: x["tags"].pop("direction"), "tags.direction"),
            ("meta.json", lambda x: x.update(recording_sha256="c"*64), "recording_sha256"),
            ("summary.json", lambda x: x.update(status="aborted"), "summary.status"),
            ("summary.json", lambda x: x.update(estop=True), "estop"),
            ("summary.json", lambda x: x.update(safety_ok=False), "safety_ok"),
            ("summary.json", lambda x: x.update(event_count=0), "event_count"),
            ("commands.jsonl", lambda x: x.update(kind="read"), "kind"),
            ("commands.jsonl", lambda x: x.update(axis=True), "axis"),
            ("commands.jsonl", lambda x: x.update(axis=6), "axis"),
            ("commands.jsonl", lambda x: x.update(t_ms=900), "回退"),
            ("trace.jsonl", lambda x: x.update(p=None), ".p"),
            ("trace.jsonl", lambda x: x.update(p=1500.0), ".p"),
            ("trace.jsonl", lambda x: x.update(seq=8), "seq"),
            ("trace.jsonl", lambda x: x.update(t_ms=float("nan")), "NaN"),
        ]:
            with self.subTest(message=message), TemporaryDirectory() as tmp:
                folder = fixture(Path(tmp), 1)
                change(folder, name, mutate)
                before = hashes(folder)
                self.assertIn(message, str(validate(folder)))
                self.assertEqual(before, hashes(folder))

    def test_vision_timeout_and_cli(self):
        with TemporaryDirectory() as tmp:
            folder = fixture(Path(tmp), 4)
            (folder/"vision.json").write_text("null")
            self.assertIn("vision", str(validate(folder)))
            (folder/"summary.json").unlink()
            r = subprocess.run([sys.executable, "-m", "experiments.validate_run", str(folder)],
                               capture_output=True)
            self.assertNotEqual(r.returncode, 0)
            self.assertIn(b"summary.json", r.stdout)
            folder = fixture(Path(tmp), 2)
            change(folder, "trace.jsonl", lambda x: x.update(p=None))
            self.assertIn("reason", str(validate(folder)))
            change(folder, "trace.jsonl", lambda x: x.update(reason="synthetic 超时"))
            self.assertEqual(validate(folder), [])
            self.assertTrue(validate(folder, "E1"))

    def test_analysis_fields(self):
        for exp, module in c.MODULES.items():
            for fn in [Path(module.__file__), BASE/"analysis/common.py"]:
                fields = dict(meta=c.META, tags=c.TAGS | c.FIELDS[exp]["tags"] | c.OPTIONAL,
                              summary=c.SUMMARY | c.END | c.FIELDS[exp]["summary"] | c.EXPERIMENTAL | c.OPTIONAL,
                              vision=c.FIELDS[exp]["vision"] or {}, frame=c.FRAME, window=c.WINDOW,
                              rule=c.RULE, e=c.EVENT | c.TARGET | c.PACKET | c.OPTIONAL)
                fields.update(v=fields["vision"], cmd=fields["e"], w=c.WINDOW)
                for node in ast.walk(ast.parse(fn.read_text("utf8"))):
                    if isinstance(node, ast.Subscript):
                        obj, keys = node.value, [node.slice]
                    elif isinstance(node, ast.Call) and ast.unparse(node.func) == "flags":
                        obj, *keys = node.args
                    elif isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr == "get":
                        obj, keys = node.func.value, node.args[:1]
                    else:
                        continue
                    name = ast.unparse(obj).removeprefix("r.")
                    if name in fields:
                        for key in keys:
                            if isinstance(key, ast.Constant) and isinstance(key.value, str):
                                self.assertIn(key.value, fields[name], (fn, name))
