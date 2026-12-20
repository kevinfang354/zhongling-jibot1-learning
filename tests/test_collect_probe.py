"""E1 合成停点，仅在临时目录写入。"""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import re
import tempfile
import unittest
from unittest.mock import patch

from experiments.analysis import common, e1
from experiments.validate_run import validate
from tools import collect_probe as c

GRID = ",".join(str(i) for i in range(1975, 2176, 25))
ARGS = ["--axis", "2", "--grid", GRID, "--low", "1900", "--high", "2230",
        "--duration-ms", "600", "--batch", "synthetic", "--condition", "test"]


class Link:
    def __init__(self, fault=None):
        self.moves, self.pose = [], [1500, 1500, 2100, 1500, 1500, 1500]
        self.ns = self.resets = self.queries = 0
        self.noise, self.closed, self.fault = True, False, fault

    def reset_input_buffer(self):
        self.resets += 1

    def write(self, frame):
        assert not self.closed
        self.frame = frame
        if frame.endswith(b"PRAD!"):
            self.queries += 1
            assert self.resets == self.queries
        elif frame != b"$IPV!":
            m = re.fullmatch(rb"#002P(\d{4})T(\d{4})!", frame)
            target = int(m[1])
            self.moves.append(target)
            self.n = 0
            self.pose[2] = target + (10 if target < self.pose[2] else 2)
        return len(frame)

    def read_until(self, *args):
        if self.frame == b"$IPV!":
            return b"@IPV2!"
        axis = int(self.frame[1:4])
        if axis == 2 and self.moves:
            if self.noise:
                self.noise = False
                return b"residue!"
            self.n += 1
            if len(self.moves) == 2 and self.fault is not None:
                return self.fault[self.n-1] if isinstance(self.fault, list) else self.fault
        return f"#{axis:03}P{self.pose[axis]:04}!".encode()

    def sleep(self, seconds):
        self.ns += round(seconds*1e9)

    def close(self):
        self.closed = True


class Probe(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.base = Path(temp.name)
        self.root = self.base/"runs/E1"
        self.out = io.StringIO()
        self.enterContext(redirect_stdout(self.out))

    def test_preview_and_bad_inputs(self):
        with patch.object(c.preflight, "open_link") as opener:
            self.assertEqual(c.main(ARGS+["--dry-run", "--desc-first"]), 0)
            text = self.out.getvalue()
            self.assertIn("01 轴 002 sweep=1 direction=-1 target_p=2175", text)
            self.assertIn("36 轴 002 sweep=2 direction=+1 target_p=2175", text)
            self.assertEqual(text.count("target_p="), 36)
            for name, bad in [("axis", "6"), ("grid", "1,2"), ("grid", GRID.replace("2000", "2010")),
                              ("low", "1975"), ("high", "2175"), ("high", "2501"),
                              ("duration-ms", "0"), ("condition", " ")]:
                self.assertEqual(c.main(ARGS+["--"+name, bad, "--dry-run"]), 1)
            self.assertEqual(c.main(ARGS), 1)
            opener.assert_not_called()

    def capture(self, link, *, dirty="", answer="确认", extra=()):
        real = c.collect

        def fake(args, rows, report):
            return real(args, rows, report, root=self.root, opener=lambda _: link)

        def git(cmd, **kwargs):
            return dirty if "status" in cmd else "a"*40

        with patch.object(c, "collect", fake), patch.object(c, "LOGS", self.base), \
                patch("builtins.input", return_value=answer), patch("subprocess.check_output", git), \
                patch("experiments.recorder.monotonic_ns", lambda: link.ns), patch.object(c, "time") as clock:
            clock.sleep.side_effect = link.sleep
            clock.monotonic.side_effect = lambda: link.ns/1e9
            return c.main(ARGS+["--port", "synthetic", *extra])

    def test_safety_before_open_and_archive(self):
        for options in [dict(dirty=" M example"), dict(answer="否")]:
            link = Link()
            self.assertEqual(self.capture(link, **options), 1)
            self.assertFalse(link.closed or link.queries)
        self.root.mkdir(parents=True)
        (self.root/"old").mkdir()
        link = Link()
        self.assertEqual(self.capture(link), 1)
        self.assertFalse(link.closed)
        self.assertEqual(list(self.root.iterdir()), [self.root/"old"])

    def test_batch(self):
        link = Link()
        report = self.base/"report.json"
        self.assertEqual(self.capture(link, extra=["--report", str(report)]), 0, self.out.getvalue())
        self.assertTrue(link.closed and not link.noise)
        grid = list(range(1975, 2176, 25))
        self.assertEqual(link.moves, ([1900]+grid+[2230]+grid[::-1])*2)
        data = json.loads(report.read_bytes())
        self.assertEqual(data["initial_p"][2], 2100)
        self.assertEqual(len(data["entries"]), 4)
        self.assertEqual(len(data["runs"]), 36)
        self.assertEqual(data["runs"][0]["reads"], [1977]*3)
        for i, row in enumerate(data["runs"]):
            folder = self.root/row["run_id"]
            self.assertEqual(validate(folder, "E1"), [])
            r = common.load(folder, "E1")
            self.assertTrue(r.tags["synthetic"])
            self.assertEqual((r.tags["direction"], r.tags["sweep"]), ((1, -1)[i//9%2], i//18+1))
            previous = data["entries"][i//9] if i%9 == 0 else data["runs"][i-1]
            self.assertEqual(r.tags["start_p"], previous["reads"][1])
        ok, report = e1.run(self.base)
        self.assertTrue(ok, report)

    def test_stop_on_read_failure(self):
        for i, fault in enumerate([b"", b"#002P2550!", b"#002P1500!", b"#004P1990!",
                                   [b"#002P1977!", b"#002P1981!"]]):
            self.root = self.base/str(i)
            link = Link(fault)
            self.assertEqual(self.capture(link), 1)
            self.assertTrue(link.closed)
            self.assertEqual(link.moves, [1900, 1975])
            folder, = self.root.iterdir()
            self.assertEqual(json.loads((folder/"summary.json").read_bytes())["status"], "failed")
            self.assertTrue(validate(folder))

    def test_hold_and_contract_failure(self):
        for i, guard in enumerate([patch.object(c.hold_guard, "metrics", return_value={"reason": "异常"}),
                                   patch.object(c, "validate", return_value=["合同错误"])]):
            self.root = self.base/str(i)
            link = Link()
            with guard:
                self.assertEqual(self.capture(link), 1)
            self.assertEqual(len(link.moves), i+1)
            folder, = self.root.iterdir()
            self.assertEqual(json.loads((folder/"summary.json").read_bytes())["status"], "failed")
